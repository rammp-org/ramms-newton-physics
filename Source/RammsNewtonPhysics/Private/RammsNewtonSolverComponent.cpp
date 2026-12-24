// Copyright RAMMP. All Rights Reserved.

#include "RammsNewtonSolverComponent.h"

#include "Async/Async.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "Internationalization/Regex.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/ScopeLock.h"
#include "MuJoCo/Core/AMjManager.h"
#include "Misc/ScopeExit.h"
#include "MuJoCo/Core/MjPhysicsEngine.h"

static TAutoConsoleVariable<int32> CVarNewtonDumpShippedScene(
	TEXT("Ramms.Newton.DumpShippedScene"),
	0,
	TEXT("Write the MJCF and assets handed to the Newton worker into ")
		TEXT("Saved/NewtonExport/ before loading. Off by default; turn on to diff ")
			TEXT("against URLab's own Saved/URLab/scene_compiled.xml."),
	ECVF_Default);
#include "RammsNewtonModelGuard.h"
#include "RammsNewtonPhysicsSettings.h"
#include "RammsNewtonWorkerClient.h"

#include <mujoco/mujoco.h>

namespace
{
	FString HandBackReason(const FString& Edit)
	{
		return FString::Printf(
			TEXT("Left to MuJoCo: the running model was changed (%s). RAMMS's brakes, stops and torque limits ")
				TEXT("work that way, and Newton would not see it"),
			*Edit);
	}
} // namespace

URammsNewtonSolverComponent::URammsNewtonSolverComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickInterval = 0.0f;
}

void URammsNewtonSolverComponent::BeginPlay()
{
	Super::BeginPlay();
	if (bActivateOnBeginPlay)
	{
		ActivateNewtonSolver();
	}
}

void URammsNewtonSolverComponent::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	DeactivateNewtonSolver();
	Super::EndPlay(EndPlayReason);
}

void URammsNewtonSolverComponent::ActivateNewtonSolver()
{
	bWantActive = true;
	bStepFailed.store(false);
	bHandedBack.store(false);
	SetStatus(TEXT("Waiting for a compiled MuJoCo model"));
}

void URammsNewtonSolverComponent::DeactivateNewtonSolver()
{
	bWantActive = false;
	UninstallHandler();

	if (Client.IsValid())
	{
		// Stop() can block behind an in-flight load_model (its request mutex),
		// so retire the client on a worker thread; background tasks hold their
		// own shared refs, making this safe even mid-load.
		TSharedPtr<FRammsNewtonWorkerClient, ESPMode::ThreadSafe> Retired = MoveTemp(Client);
		Client.Reset();
		Async(EAsyncExecution::ThreadPool, [Retired]() { Retired->Stop(); });
	}
	bLoadInFlight = false;
	bResyncInFlight = false;
	// Close the epoch so a bind or seed still in flight cannot finish an
	// install into the session that replaces this one.
	InstallGeneration.fetch_add(1);
	ResyncState = MakeShared<FResyncState, ESPMode::ThreadSafe>();
	bPendingStepHadMocap = false;
	bSteppingForPush.store(false);
	AchievedHz.store(0.0f);
	SetStatus(TEXT("Inactive (URLab stepping locally)"));
}

void URammsNewtonSolverComponent::StopWithReason(const FString& Reason)
{
	DeactivateNewtonSolver();
	// After the deactivation, whose own status says only that it happened.
	SetStatus(Reason);
	UE_LOG(LogRammsNewton, Warning, TEXT("[NewtonSolver] %s"), *Reason);
	if (GEngine)
	{
		GEngine->AddOnScreenDebugMessage(
			reinterpret_cast<uint64>(this), 15.0f, FColor::Orange, FString::Printf(TEXT("Newton: %s"), *Reason));
	}
}

bool URammsNewtonSolverComponent::IsNewtonStepping() const
{
	return bHandlerInstalled && !bStepFailed.load() && !bSteppingForPush.load();
}

FString URammsNewtonSolverComponent::GetStatusText() const
{
	FScopeLock Lock(&StatusMutex);
	return StatusText;
}

void URammsNewtonSolverComponent::SetStatus(const FString& InStatus)
{
	{
		FScopeLock Lock(&StatusMutex);
		if (StatusText == InStatus)
		{
			return;
		}
		StatusText = InStatus;
	}
	UE_LOG(LogRammsNewton, Log, TEXT("[NewtonSolver] %s"), *InStatus);
}

UMjPhysicsEngine* URammsNewtonSolverComponent::FindEngine() const
{
	AAMjManager* Manager = AAMjManager::GetManager();
	return Manager ? Manager->PhysicsEngine : nullptr;
}

void URammsNewtonSolverComponent::TickComponent(
	float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

	if (!bWantActive)
	{
		return;
	}

	// Handler-reported failure or a dead worker → return stepping to URLab.
	// Stay deactivated; the user can retry via ActivateNewtonSolver().
	if (bHandlerInstalled && (bStepFailed.load() || !Client.IsValid() || !Client->IsWorkerProcessAlive()))
	{
		const FString Reason = bStepFailed.load() ? GetStatusText() : FString(TEXT("the worker process is gone"));
		StopWithReason(bHandedBack.load()
				? Reason
				: FString::Printf(TEXT("Newton stopped and MuJoCo took over: %s"), *Reason));
		return;
	}

	// Achieved worker step rate, 5 s sliding window (bridge health metric —
	// pipelined stepping should sit near the physics rate, not ~0.1x of it).
	if (bHandlerInstalled)
	{
		const double Now = FPlatformTime::Seconds();
		const double Window = Now - HzWindowStart;
		if (Window >= 5.0)
		{
			const uint64 Count = StepCounter.load();
			const float	 Hz = static_cast<float>(static_cast<double>(Count - HzWindowStartCount) / Window);
			AchievedHz.store(Hz);
			HzWindowStart = Now;
			HzWindowStartCount = Count;
			UE_LOG(LogRammsNewton, Verbose, TEXT("[NewtonSolver] Achieved %.1f worker steps/s"), Hz);
		}
	}

	UMjPhysicsEngine* Engine = FindEngine();
	if (!Engine || !Engine->GetModel())
	{
		return; // manager not up / model not compiled yet — keep waiting
	}

	// Beta resolves Auto -> Live/Direct/Puppet on the engine; the manager only
	// carries the authored preference, so asking it would miss the resolution.
	if (Engine->GetStepMode() != EStepMode::Live)
	{
		SetStatus(TEXT("Manager is in Direct/Puppet step mode — Newton requires Live mode"));
		return;
	}

	// Service lifecycle resyncs raised by the step handler. While a resync is
	// pending or in flight, the handler steps locally (mj_step) so the sim
	// keeps running; the worker rejoins once its state is aligned again.
	// Reset mirrors the reset in the worker (v1 = full model rebuild) and
	// then injects the engine's CURRENT state via set_state, so the local
	// steps taken during the rebuild cause no divergence. A snapshot restore
	// skips the rebuild and just injects.
	// Only while the worker still mirrors the engine's model: this branch sits
	// above the rebind below, so without the model check a resync raised around
	// a recompile would capture state from the NEW model and set_state it into
	// a worker still holding the old one -- mismatched nq, a rejected RPC, and
	// the whole backend dropped over what should have been a rebind. A rebind
	// supersedes any pending request anyway; FinishInstall clears it.
	const uint32		 PendingSnapshot = ResyncState->Pending.load();
	const EResyncRequest Resync = ResyncKind(PendingSnapshot);
	if (bHandlerInstalled && Resync != EResyncRequest::None && !bResyncInFlight
		&& Engine->GetModel() == ExpectedModel.load())
	{
		const bool bIsReset = Resync == EResyncRequest::Reset;
		bResyncInFlight = true;
		SetStatus(bIsReset
				? TEXT("Sim reset — resetting Newton worker + injecting state")
				: TEXT("Snapshot restore — injecting state into Newton worker"));
		TWeakObjectPtr<URammsNewtonSolverComponent> WeakThis(this);
		const uint32								Generation = InstallGeneration.load();
		// Set under the engine's lock by the retire below, read on the game
		// thread once the reply lands.
		TSharedRef<std::atomic<bool>, ESPMode::ThreadSafe> Retired = MakeShared<std::atomic<bool>, ESPMode::ThreadSafe>(false);
		BeginStateSync(bIsReset, ExpectedModel.load(), [WeakThis, bIsReset, Generation, Retired](EStateSyncResult Result, FString Error) {
				URammsNewtonSolverComponent* This = WeakThis.Get();
				if (!This)
				{
					return;
				}
				if (This->InstallGeneration.load() != Generation)
				{
					// The handler was reinstalled while this was in flight, so
					// this reply describes a session that no longer exists.
					// Touching PendingResync or LastSteppedTime here would
					// corrupt the new one.
					return;
				}
				This->bResyncInFlight = false;
				if (!This->bWantActive || !This->bHandlerInstalled)
				{
					return;
				}
				if (Result == EStateSyncResult::StaleModel)
				{
					// The model moved under the sync, so nothing was injected.
					// Not a backend failure: leave bStepFailed alone and let
					// Tick's rebind -- now unblocked, the flag above is clear --
					// reload the worker against the new model. The request
					// stays pending and FinishInstall retires it.
					This->SetStatus(TEXT("Model changed during resync — rebinding"));
					return;
				}
				if (Result != EStateSyncResult::Ok)
				{
					This->SetStatus(FString::Printf(
						TEXT("Worker %s failed: %s"),
						bIsReset ? TEXT("reset resync") : TEXT("snapshot-restore set_state"), *Error));
					This->bStepFailed.store(true); // next Tick falls back cleanly
					return;
				}
				// The request was retired under the engine's lock, back when
				// the state was injected -- not here. See BeginStateSync: by
				// the time this reply reaches the game thread the physics
				// thread has been free to run for a whole hop, and any step it
				// took in that window would be stranded on the engine side.
				if (!Retired->load())
				{
					// A newer request landed before the injection retired this
					// one. Say so rather than reporting the success of a sync
					// that has already been overtaken.
					This->SetStatus(TEXT("Resync superseded by a newer request — re-syncing"));
					return;
				}
				This->SetStatus(bIsReset
						? TEXT("Newton stepping active (reset + state resync)")
						: TEXT("Newton stepping active (snapshot restored via set_state)")); },
			// Runs on the worker thread with the engine's CallbackMutex still
			// held, immediately after the state lands in the worker. Touches
			// only the shared resync state, never the component, so it needs
			// no weak-pointer resolve off the game thread.
			[State = ResyncState, Serviced = PendingSnapshot, Retired](double InjectedTime) {
				// Clear the exact request serviced -- same kind AND same
				// occurrence -- so anything raised while the RPC was out
				// survives for the next Tick to service.
				uint32 Expected = Serviced;
				if (State->Pending.compare_exchange_strong(Expected, 0))
				{
					// The engine cannot have stepped since the injection, so
					// this baseline matches what the worker now holds.
					State->LastSteppedTime.store(InjectedTime);
					Retired->store(true);
				} });
		return;
	}

	// (Re)bind whenever URLab's compiled model is not the one the worker mirrors.
	// Not while a resync is still out, though: the generation check on its
	// completion only suppresses the reply, it cannot recall the RPCs. The
	// client is shared across installs and takes its request mutex per call,
	// so load_model would be free to interleave between that sync's reset and
	// its set_state -- injecting the old model's state into the newly loaded
	// worker. Deferring costs a tick; the sync completes in milliseconds, and
	// a dead worker clears the flag through the failure path rather than
	// pinning it.
	if (Engine->GetModel() != ExpectedModel.load() && !bLoadInFlight && !bResyncInFlight)
	{
		if (bHandlerInstalled)
		{
			UE_LOG(LogRammsNewton, Log, TEXT("[NewtonSolver] Model recompiled — rebinding worker"));
			UninstallHandler();
		}
		BeginBind(Engine);
	}
}

namespace
{
	/**
	 * Rewrite `file="some/dir/name.ext"` to `file="name.ext"`.
	 *
	 * The worker writes every asset flat into one scene directory, so a
	 * reference carrying a directory would not resolve there. This is the same
	 * transform URLab's own bridge applies before shipping a scene.
	 */
	void FlattenAssetPaths(FString& Xml)
	{
		FString Flattened;
		Flattened.Reserve(Xml.Len());
		const FRegexPattern Pattern(TEXT("file=\"([^\"]*?)([^/\\\\\"]+)\""));
		FRegexMatcher		Matcher(Pattern, Xml);
		int32				Cursor = 0;
		while (Matcher.FindNext())
		{
			Flattened += Xml.Mid(Cursor, Matcher.GetMatchBeginning() - Cursor);
			Flattened += FString::Printf(TEXT("file=\"%s\""), *Matcher.GetCaptureGroup(2));
			Cursor = Matcher.GetMatchEnding();
		}
		Flattened += Xml.Mid(Cursor);
		Xml = MoveTemp(Flattened);
	}
} // namespace

bool URammsNewtonSolverComponent::SerializeCompiledModel(
	UMjPhysicsEngine* Engine, FString& OutXml, TMap<FString, TArray<uint8>>& OutAssets, FString& OutError)
{
	return SerializeCompiledModel(Engine, OutXml, OutAssets, OutError, nullptr);
}

bool URammsNewtonSolverComponent::SerializeCompiledModel(
	UMjPhysicsEngine* Engine, FString& OutXml, TMap<FString, TArray<uint8>>& OutAssets, FString& OutError,
	FRammsNewtonModelGuard* OutGuard)
{
	// Beta removed the engine's raw mjSpec accessor and its ActiveAssetPaths
	// list. BuildCompiledScene replaces both, and is the same source the bridge
	// handshake's `mjcf_compiled` comes from, so the worker now receives exactly
	// the scene a remote client would be given. It hands back the MJCF text the
	// compiler was actually handed rather than a re-serialisation of the model,
	// which matters here: re-serialising flattens the participant structure away.
	FMjCompiledScene Scene;
	if (!Engine->BuildCompiledScene(Scene, OutError))
	{
		if (OutError.IsEmpty())
		{
			OutError = TEXT("engine could not build a compiled scene");
		}
		return false;
	}

	// AssetFiles maps the name the MJCF mounts an asset under to the file it
	// came from, so the key is what to ship it as — not the file's own name,
	// which need not match. Read first: the flatten pass below needs them
	// mounted, or a scene referencing meshes will not compile.
	for (const TPair<FString, FString>& Asset : Scene.AssetFiles)
	{
		TArray<uint8> Data;
		if (!FFileHelper::LoadFileToArray(Data, *Asset.Value))
		{
			OutError = FString::Printf(
				TEXT("failed to read asset '%s' (mounted as '%s')"), *Asset.Value, *Asset.Key);
			return false;
		}
		// Ship it under the name the flattened XML will ask for. FlattenAssetPaths
		// rewrites every file= reference down to its basename, so a mounted name
		// carrying a directory would be written to disk at a path the scene no
		// longer mentions and the worker's load would fail on a missing file.
		const FString ShippedName = FPaths::GetCleanFilename(Asset.Key);
		if (const TArray<uint8>* Existing = OutAssets.Find(ShippedName))
		{
			// Two mounts colliding on one basename is unrecoverable rather than
			// something to resolve by picking a winner: flattening has already
			// made the scene's two references indistinguishable. Identical bytes
			// are the one harmless case.
			if (*Existing != Data)
			{
				OutError = FString::Printf(
					TEXT("two different assets flatten to '%s' (one of them is '%s'); ")
						TEXT("rename one in the scene so the flattened references stay distinct"),
					*ShippedName, *Asset.Value);
				return false;
			}
			continue;
		}
		OutAssets.Add(ShippedName, MoveTemp(Data));
	}

	// Newton's MJCF importer does not implement MuJoCo's <attach> / <model
	// file=...> composition: handed such a scene it silently yields zero
	// bodies and zero joints, and the only symptom downstream is "the model
	// must have at least one joint". Plain MuJoCo reads the same file
	// correctly, so this is an importer gap rather than a bad scene.
	//
	// URLab beta emits exactly that shape — each articulation is a participant
	// attached into the scene — so the scene has to be flattened into a single
	// document before it goes on the wire. Parsing it with the participants and
	// assets mounted in a VFS, compiling, and re-serialising resolves every
	// attach; it is the same round trip URLab performs for its own debug
	// artifact, and the compile is not optional because MuJoCo refuses to write
	// XML for a spec it has not compiled ("Only compiled model can be written").
	{
		mjVFS Vfs;
		mj_defaultVFS(&Vfs);
		ON_SCOPE_EXIT
		{
			mj_deleteVFS(&Vfs);
		};

		TArray<FTCHARToUTF8> Held;
		Held.Reserve(Scene.ParticipantXml.Num());
		for (const TPair<FString, FString>& Participant : Scene.ParticipantXml)
		{
			FString ParticipantXml = Participant.Value;
			FlattenAssetPaths(ParticipantXml);
			const int32 Index = Held.Emplace(*ParticipantXml);
			mj_addBufferVFS(&Vfs, TCHAR_TO_UTF8(*Participant.Key), Held[Index].Get(), Held[Index].Length());
		}
		for (const TPair<FString, TArray<uint8>>& Asset : OutAssets)
		{
			mj_addBufferVFS(&Vfs, TCHAR_TO_UTF8(*Asset.Key), Asset.Value.GetData(), Asset.Value.Num());
		}

		FString SceneXml = Scene.Xml;
		FlattenAssetPaths(SceneXml);

		char	SpecError[1024] = { 0 };
		mjSpec* Spec = mj_parseXMLString(TCHAR_TO_UTF8(*SceneXml), &Vfs, SpecError, sizeof(SpecError));
		if (!Spec)
		{
			OutError = FString::Printf(TEXT("could not parse the compiled scene: %s"), UTF8_TO_TCHAR(SpecError));
			return false;
		}
		ON_SCOPE_EXIT
		{
			mj_deleteSpec(Spec);
		};

		// The manager's <option> overrides are written onto the compiled model
		// and are not in the text it was compiled from, so take the options from
		// the model that is running: a scene whose manager sets its own gravity
		// or solver would otherwise step differently in the worker. Except the
		// noslip pass, which RAMMS raises and lowers while running.
		{
			FScopeLock Lock(&Engine->CallbackMutex);
			if (const mjModel* Running = Engine->GetModel())
			{
				const int	 NoSlipIterations = Spec->option.noslip_iterations;
				const mjtNum NoSlipTolerance = Spec->option.noslip_tolerance;
				Spec->option = Running->opt;
				Spec->option.noslip_iterations = NoSlipIterations;
				Spec->option.noslip_tolerance = NoSlipTolerance;
			}
		}

		// Compiled to satisfy the writer, and for the guard to remember.
		if (mjModel* Compiled = mj_compile(Spec, &Vfs))
		{
			if (OutGuard)
			{
				OutGuard->Capture(Compiled);
			}
			mj_deleteModel(Compiled);
		}
		else
		{
			OutError = FString::Printf(
				TEXT("the compiled scene did not recompile for flattening: %s"), UTF8_TO_TCHAR(mjs_getError(Spec)));
			return false;
		}

		// Sized before the call, then once against the size MuJoCo asks for: a
		// positive return is the length it wants, not a failure.
		TArray<char> Buffer;
		Buffer.SetNumZeroed(1 << 16);
		char  SaveError[1024] = { 0 };
		int32 Result = mj_saveXMLString(Spec, Buffer.GetData(), Buffer.Num(), SaveError, sizeof(SaveError));
		if (Result > 0)
		{
			Buffer.SetNumZeroed(Result + 1);
			Result = mj_saveXMLString(Spec, Buffer.GetData(), Buffer.Num(), SaveError, sizeof(SaveError));
		}
		if (Result != 0)
		{
			OutError = FString::Printf(TEXT("could not flatten the compiled scene: %s"), UTF8_TO_TCHAR(SaveError));
			return false;
		}
		OutXml = UTF8_TO_TCHAR(Buffer.GetData());
	}
	if (OutXml.IsEmpty())
	{
		OutError = TEXT("flattening produced no XML");
		return false;
	}

	return true;
}

void URammsNewtonSolverComponent::BeginBind(UMjPhysicsEngine* Engine)
{
	mjModel* Model = Engine->GetModel();

	FString						 Xml;
	TMap<FString, TArray<uint8>> Assets;
	FString						 Error;
	Guard = MakeShared<FRammsNewtonModelGuard, ESPMode::ThreadSafe>();
	if (!SerializeCompiledModel(Engine, Xml, Assets, Error, Guard.Get()))
	{
		SetStatus(FString::Printf(TEXT("Model serialization failed: %s"), *Error));
		bWantActive = false;
		return;
	}

	// A robot already held or limited is known not to be one for Newton before
	// a worker is started for it. The step handler keeps asking.
	{
		FScopeLock Lock(&Engine->CallbackMutex);
		if (Engine->GetModel() == Model)
		{
			Error = Guard->FindEdit(Model, Engine->GetData());
		}
	}
	if (!Error.IsEmpty())
	{
		StopWithReason(HandBackReason(Error));
		return;
	}

	// What we actually put on the wire, written next to the engine's own
	// scene_compiled.xml so the two can be diffed. A model that loads in the
	// worker standalone but fails through the bridge is a shipping bug, and
	// without this the only evidence is the worker's error text.
	if (CVarNewtonDumpShippedScene.GetValueOnAnyThread() != 0)
	{
		const FString DumpDir = FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("NewtonExport"));
		bool		  bWrote = FFileHelper::SaveStringToFile(Xml,
			*FPaths::Combine(DumpDir, TEXT("shipped_scene.xml")),
			FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
		for (const TPair<FString, TArray<uint8>>& Asset : Assets)
		{
			bWrote &= FFileHelper::SaveArrayToFile(Asset.Value, *FPaths::Combine(DumpDir, Asset.Key));
		}
		// A diagnostic that reports success it did not have is worse than no
		// diagnostic: the next person reads the line and trusts the files.
		UE_CLOG(bWrote, LogRammsNewton, Log,
			TEXT("[NewtonSolver] Dumped shipped scene (%d chars, %d asset(s)) to %s"),
			Xml.Len(), Assets.Num(), *DumpDir);
		UE_CLOG(!bWrote, LogRammsNewton, Warning,
			TEXT("[NewtonSolver] Failed to write part of the shipped-scene dump to %s"), *DumpDir);
	}

	if (!Client.IsValid())
	{
		Client = MakeShared<FRammsNewtonWorkerClient, ESPMode::ThreadSafe>();
	}

	bLoadInFlight = true;
	// Open a new session epoch here, not at FinishInstall. Everything below is
	// asynchronous and lands on the game thread minutes later in the worst
	// case; without a marker taken at the start, a callback from a session
	// that has since been torn down cannot tell that it is stale, and the
	// checks it does make (bWantActive, same model) all pass again after a
	// deactivate/reactivate onto the same model.
	const uint32 BindGeneration = InstallGeneration.fetch_add(1) + 1;
	SetStatus(TEXT("Loading model into Newton worker (first load may compile GPU kernels)"));

	// Snapshot everything the background task needs; it must not touch the
	// component (except via the weak ptr on the game thread at the end).
	TSharedPtr<FRammsNewtonWorkerClient, ESPMode::ThreadSafe> LocalClient = Client;
	TWeakObjectPtr<URammsNewtonSolverComponent>				  WeakThis(this);
	TWeakObjectPtr<UMjPhysicsEngine>						  WeakEngine(Engine);
	const int32												  ModelNq = Model->nq;
	const int32												  ModelNv = Model->nv;
	const int32												  ModelNu = Model->nu;
	const double											  ModelTimestep = Model->opt.timestep;

	Async(EAsyncExecution::ThreadPool,
		[LocalClient, WeakThis, WeakEngine, Model, ModelNq, ModelNv, ModelNu, ModelTimestep,
			BindGeneration, Xml = MoveTemp(Xml), Assets = MoveTemp(Assets)]() {
			const URammsNewtonPhysicsSettings& Settings = URammsNewtonPhysicsSettings::Get();
			FString							   BindError;
			FRammsNewtonModelInfo			   Info;
			bool							   bBound = false;

			do
			{
				if (!LocalClient->Start(BindError))
				{
					break;
				}

				FRammsNewtonCapabilities Caps;
				if (!LocalClient->Hello(Caps, BindError))
				{
					break;
				}

				FString Solver = RammsNewton::SolverWireName(Settings.Solver);
				if (!Caps.SupportsSolver(Solver))
				{
					if (Settings.bFallBackToCpuSolver && Caps.SupportsSolver(TEXT("mujoco_cpu")))
					{
						UE_LOG(LogRammsNewton, Warning,
							TEXT("[NewtonSolver] Solver '%s' unavailable (%s) — using mujoco_cpu"),
							*Solver, *Caps.CudaError);
						Solver = TEXT("mujoco_cpu");
					}
					else
					{
						BindError = FString::Printf(
							TEXT("solver '%s' unavailable: %s"), *Solver, Caps.Error.IsEmpty() ? *Caps.CudaError : *Caps.Error);
						break;
					}
				}

				if (!LocalClient->LoadModel(Xml, Assets, Solver, Info, BindError))
				{
					break;
				}

				for (const FString& Difference : Info.Warnings)
				{
					UE_LOG(LogRammsNewton, Warning,
						TEXT("[NewtonSolver] Newton's copy of the model differs, %s"), *Difference);
				}

				if (Info.Nq != ModelNq || Info.Nv != ModelNv || Info.Nu != ModelNu)
				{
					BindError = FString::Printf(
						TEXT("layout mismatch: worker nq/nv/nu %d/%d/%d vs engine %d/%d/%d"),
						Info.Nq, Info.Nv, Info.Nu, ModelNq, ModelNv, ModelNu);
					break;
				}
				if (!FMath::IsNearlyEqual(Info.Timestep, ModelTimestep, 1e-9))
				{
					UE_LOG(LogRammsNewton, Warning,
						TEXT("[NewtonSolver] Worker timestep %g differs from engine %g"),
						Info.Timestep, ModelTimestep);
				}

				if (Settings.bVerifyLivenessAfterLoad)
				{
					// A miscompiled kernel cache yields a loaded-but-frozen or
					// NaN sim; a few free steps expose the worst of it.
					FRammsNewtonStepResult Probe;
					FString				   LivenessError;
					if (!LocalClient->Step({}, {}, {}, 3, Probe, LivenessError))
					{
						BindError = FString::Printf(TEXT("liveness step failed: %s"), *LivenessError);
						break;
					}
					bool bFinite = true;
					for (double Value : Probe.Qpos)
					{
						bFinite &= FMath::IsFinite(Value);
					}
					for (double Value : Probe.Qvel)
					{
						bFinite &= FMath::IsFinite(Value);
					}
					if (!bFinite)
					{
						BindError = TEXT("liveness check produced non-finite state (miscompiled kernels?)");
						break;
					}
					FRammsNewtonStepResult Unused;
					if (!LocalClient->ResetSim(Unused, LivenessError))
					{
						BindError = FString::Printf(TEXT("post-liveness reset failed: %s"), *LivenessError);
						break;
					}
				}

				bBound = true;
			}
			while (false);

			AsyncTask(ENamedThreads::GameThread,
				[WeakThis, WeakEngine, Model, Info, BindError, bBound, BindGeneration]() {
					URammsNewtonSolverComponent* This = WeakThis.Get();
					if (!This)
					{
						return;
					}
					if (This->InstallGeneration.load() != BindGeneration)
					{
						// A deactivate, or another bind, happened while this
						// load was out. bLoadInFlight and Client belong to that
						// newer session now, so touch neither -- clearing the
						// flag here would let Tick install a handler against a
						// worker still loading its model.
						return;
					}
					// Deliberately NOT clearing bLoadInFlight here. On the mid-run
					// path InstallHandler returns as soon as it has kicked off the
					// asynchronous seed, and ExpectedModel is only stored in
					// FinishInstall — so between the two, Tick's rebind guard
					// (GetModel() != ExpectedModel && !bLoadInFlight) is true and
					// would call BeginBind again every frame, re-flattening the
					// scene and re-running load_model on the worker, which
					// rebuilds the Newton model at t=0 underneath the set_state
					// still in flight. Since a worker load takes seconds, the
					// engine has always advanced by then, so the mid-run path is
					// the normal activation path rather than an edge case.
					// FinishInstall and every refusal below clear the flag.
					if (!This->bWantActive)
					{
						This->bLoadInFlight = false;
						return; // deactivated while loading
					}
					UMjPhysicsEngine* Engine = WeakEngine.Get();
					if (!bBound)
					{
						This->SetStatus(FString::Printf(TEXT("Newton bind failed: %s"), *BindError));
						This->bWantActive = false;
						This->bLoadInFlight = false;
						return;
					}
					if (!Engine || Engine->GetModel() != Model)
					{
						// Recompiled while we were loading; Tick must be free to
						// rebind, so the guard has to come down here.
						This->SetStatus(TEXT("Model changed during load — rebinding"));
						This->bLoadInFlight = false;
						return;
					}
					This->ModelInfo = Info;
					This->InstallHandler(Engine, Model);
				});
		});
}

void URammsNewtonSolverComponent::BeginStateSync(bool bResetWorkerFirst,
	const mjModel_* ExpectedModelForSync, TFunction<void(EStateSyncResult, FString)> OnDone,
	TFunction<void(double)> OnInjectedUnderLock)
{
	TSharedPtr<FRammsNewtonWorkerClient, ESPMode::ThreadSafe> LocalClient = Client;
	TWeakObjectPtr<UMjPhysicsEngine>						  WeakEngine = BoundEngine;
	if (!LocalClient.IsValid())
	{
		OnDone(EStateSyncResult::Failed, TEXT("no worker client"));
		return;
	}
	Async(EAsyncExecution::ThreadPool,
		[LocalClient, WeakEngine, OnDone, OnInjectedUnderLock, bResetWorkerFirst,
			ExpectedModelForSync]() {
			FRammsNewtonStepResult Unused;
			FString				   Error;
			bool				   bOk = true;
			bool				   bStaleModel = false;

			if (bResetWorkerFirst)
			{
				bOk = LocalClient->ResetSim(Unused, Error);
			}

			if (bOk)
			{
				// Capture AND inject under CallbackMutex. Releasing it between
				// the two lets the fallback handler keep calling mj_step while
				// set_state is in flight, so the worker is seeded from a state
				// the engine has already moved past — and the first Newton
				// writeback then rolls the pose back by every step taken during
				// the RPC. Holding the lock stalls the physics thread for the
				// duration instead, which is a hitch on a rare event rather
				// than a silent rewind on every one.
				//
				// Cost, stated honestly: ~1 ms in the measured happy path, but
				// the worst case is two timeouts rather than one — Request()
				// drains any in-flight pipelined step before sending, and both
				// that drain and the set_state itself are bounded by
				// StepTimeoutSeconds. A dead worker therefore stalls the
				// physics thread for up to 2 * StepTimeoutSeconds (4 s at the
				// default) before the failure path runs.
				TArray<double> Qpos, Qvel, Act;
				double		   Time = -1.0;
				if (UMjPhysicsEngine* Engine = WeakEngine.Get())
				{
					FScopeLock Lock(&Engine->CallbackMutex);
					mjModel*   Model = Engine->GetModel();
					mjData*	   Data = Engine->GetData();
					if (ExpectedModelForSync && Model != ExpectedModelForSync)
					{
						// URLab swapped the compiled model between the caller's
						// check and this lock. Capturing now would send the new
						// model's state to a worker still holding the old one:
						// a layout mismatch, which the worker rejects, which the
						// caller would read as a dead backend and drop Newton
						// entirely -- over what is only a rebind.
						bStaleModel = true;
					}
					else if (Model && Data)
					{
						Qpos.Append(Data->qpos, Model->nq);
						Qvel.Append(Data->qvel, Model->nv);
						if (Model->na > 0)
						{
							Act.Append(Data->act, Model->na);
						}
						Time = Data->time;
						bOk = LocalClient->SetState(Qpos, Qvel, Act, Time, Unused, Error);
						if (bOk && OnInjectedUnderLock)
						{
							// Still under CallbackMutex. Retiring the request
							// out on the game thread instead would leave a
							// whole hop in which the handler still sees the
							// request pending, steps locally, and strands those
							// steps: the worker is at the state we just
							// injected, so its next writeback rolls the engine
							// back over them.
							OnInjectedUnderLock(Time);
						}
					}
				}
				if (Time < 0.0 && !bStaleModel)
				{
					bOk = false;
					Error = TEXT("engine/model unavailable while capturing state");
				}
			}

			const EStateSyncResult Result = bStaleModel ? EStateSyncResult::StaleModel
				: bOk									? EStateSyncResult::Ok
														: EStateSyncResult::Failed;
			AsyncTask(ENamedThreads::GameThread,
				[OnDone, Result, Error]() { OnDone(Result, Error); });
		});
}

void URammsNewtonSolverComponent::InstallHandler(UMjPhysicsEngine* Engine, mjModel_* BoundModel)
{
	// The worker sits at the model's initial state after load. If the engine
	// already advanced (long GPU-kernel compile, mid-run activation), seed
	// the worker with the engine's CURRENT state via set_state instead of
	// resetting the whole simulation.
	double EngineTime = 0.0;
	bool   bStaleModel = false;
	{
		FScopeLock Lock(&Engine->CallbackMutex);
		// Checked under the same lock as the state read, and against the model
		// the worker actually loaded -- not a fresh GetModel(). The bind did
		// check the model before calling in, but acquiring this lock can wait,
		// so re-reading here would adopt whatever URLab has compiled by now and
		// call it the expected model while the worker still holds the old one.
		if (Engine->GetModel() != BoundModel)
		{
			bStaleModel = true;
		}
		else if (mjData* Data = Engine->GetData())
		{
			EngineTime = Data->time;
		}
	}
	if (bStaleModel)
	{
		// Nothing was installed, so drop the guard and let Tick rebind.
		bLoadInFlight = false;
		SetStatus(TEXT("Model changed before install — rebinding"));
		return;
	}
	if (EngineTime > UE_KINDA_SMALL_NUMBER)
	{
		UE_LOG(LogRammsNewton, Log,
			TEXT("[NewtonSolver] Sim advanced to t=%.3fs during worker load — seeding worker via set_state"),
			EngineTime);
		SetStatus(FString::Printf(TEXT("Seeding worker state at t=%.3fs"), EngineTime));
		BoundEngine = Engine; // BeginStateSync captures from BoundEngine
		TWeakObjectPtr<URammsNewtonSolverComponent> WeakThis(this);
		TWeakObjectPtr<UMjPhysicsEngine>			WeakEngine(Engine);
		mjModel*									Model = BoundModel;
		// The seed and its fallback reset both finish an install, so they need
		// the same staleness check the bind does: without it a seed from a
		// torn-down session installs a handler over the session that replaced
		// it, having injected state into a client that is no longer the one
		// the handler will step.
		const uint32 SeedGeneration = InstallGeneration.load();
		BeginStateSync(/*bResetWorkerFirst=*/false, Model,
			[WeakThis, WeakEngine, Model, SeedGeneration](EStateSyncResult Result, FString Error) {
				URammsNewtonSolverComponent* This = WeakThis.Get();
				if (!This || !This->bWantActive)
				{
					return;
				}
				if (This->InstallGeneration.load() != SeedGeneration)
				{
					return; // belongs to a session that is gone
				}
				UMjPhysicsEngine* Engine = WeakEngine.Get();
				if (!Engine || Engine->GetModel() != Model || Result == EStateSyncResult::StaleModel)
				{
					// Clear the load flag, or the rebind this defers to can
					// never run: Tick's guard is (GetModel() != ExpectedModel
					// && !bLoadInFlight), FinishInstall is the only other place
					// that clears it, and this path never reaches it. The
					// status would then promise a rebind forever while the
					// solver sat idle.
					This->bLoadInFlight = false;
					This->SetStatus(TEXT("Model changed during state seeding — rebinding"));
					return; // Tick's rebind picks it up
				}
				if (Result == EStateSyncResult::Ok)
				{
					This->FinishInstall(Engine, Model);
					return;
				}
				if (This->bResetSimOnActivate)
				{
					UE_LOG(LogRammsNewton, Warning,
						TEXT("[NewtonSolver] set_state seeding failed (%s) — falling back to a sim reset"),
						*Error);
					// Reset BOTH sides. A set_state that timed out may still have
					// been applied, and one that failed part-way leaves the worker
					// somewhere unknown; resetting only the engine would let the
					// first reply overwrite the freshly reset state with that
					// unknown one.
					//
					// Off the game thread: a v1 worker reset is a full model
					// rebuild and is budgeted LoadTimeoutSeconds (600 s by
					// default), so calling it here — inside a lambda AsyncTask'd
					// to the game thread — would freeze the editor for minutes
					// against a wedged worker. Only the engine reset and the
					// install hop back.
					TSharedPtr<FRammsNewtonWorkerClient, ESPMode::ThreadSafe> ResetClient = This->Client;
					TWeakObjectPtr<URammsNewtonSolverComponent>				  WeakSelf(This);
					TWeakObjectPtr<UMjPhysicsEngine>						  WeakEng(Engine);
					Async(EAsyncExecution::ThreadPool, [ResetClient, WeakSelf, WeakEng, SeedGeneration, Model]() {
						FString				   ResetError;
						FRammsNewtonStepResult ResetState;
						const bool			   bReset =
							!ResetClient.IsValid() || ResetClient->ResetSim(ResetState, ResetError);
						AsyncTask(ENamedThreads::GameThread,
							[WeakSelf, WeakEng, bReset, ResetError, SeedGeneration, Model]() {
								URammsNewtonSolverComponent* Self = WeakSelf.Get();
								UMjPhysicsEngine*			 Eng = WeakEng.Get();
								if (!Self || !Eng || !Self->bWantActive)
								{
									return;
								}
								if (Self->InstallGeneration.load() != SeedGeneration)
								{
									return; // belongs to a session that is gone
								}
								if (Eng->GetModel() != Model)
								{
									// The epoch cannot catch this one: bLoadInFlight is held
									// across the seed, which is what stops Tick from starting
									// the rebind that would advance it. So a model swap during
									// the reset -- and a v1 worker reset is budgeted
									// LoadTimeoutSeconds, so the window is long -- would have
									// FinishInstall record the new model as expected and
									// install a handler over a worker still holding the old
									// one. Drop the guard instead and let Tick rebind.
									Self->bLoadInFlight = false;
									Self->SetStatus(TEXT("Model changed during reset fallback — rebinding"));
									return;
								}
								if (!bReset)
								{
									Self->SetStatus(FString::Printf(
										TEXT("Refusing to attach: worker reset failed after a failed seed (%s)"),
										*ResetError));
									Self->bWantActive = false;
									Self->bLoadInFlight = false;
									return;
								}
								Eng->ResetSimulation();
								Self->FinishInstall(Eng, Model);
							});
					});
					return;
				}
				This->SetStatus(FString::Printf(
					TEXT("Refusing to attach: set_state seeding failed (%s) and bResetSimOnActivate is off"),
					*Error));
				This->bWantActive = false;
				This->bLoadInFlight = false;
			});
		return;
	}

	FinishInstall(Engine, BoundModel);
}

void URammsNewtonSolverComponent::RaiseResync(EResyncRequest Kind)
{
	// Physics thread. Lock-free because the step handler runs under the
	// engine's CallbackMutex and must not take another lock behind it.
	uint32 Cur = ResyncState->Pending.load();
	for (;;)
	{
		// Reset subsumes SetState -- it rebuilds the worker's model and then
		// injects state, where SetState only injects. Downgrading a pending
		// Reset would leave the worker running a model the engine has already
		// thrown away.
		const EResyncRequest Wanted = ResyncKind(Cur) == EResyncRequest::Reset ? EResyncRequest::Reset : Kind;
		const uint32		 Next = (((Cur >> ResyncCountShift) + 1) << ResyncCountShift) | static_cast<uint32>(Wanted);
		if (ResyncState->Pending.compare_exchange_weak(Cur, Next))
		{
			return;
		}
	}
}

void URammsNewtonSolverComponent::FinishInstall(UMjPhysicsEngine* Engine, mjModel_* BoundModel)
{
	// The install is done, so Tick may judge the binding again from here on.
	bLoadInFlight = false;
	// Anything still in flight from a previous installation is now stale.
	InstallGeneration.fetch_add(1);
	// Including a resync: its completion takes the generation-mismatch early
	// return above, which deliberately touches no per-session state — so this
	// flag has to be cleared by whoever starts the new generation. Left set it
	// stays set for the rest of the session, Tick's !bResyncInFlight guard
	// never passes again, and every later reset or snapshot restore goes
	// unserviced with the handler silently stepping locally forever.
	bResyncInFlight = false;
	BoundEngine = Engine;
	ExpectedModel.store(BoundModel);
	bStepFailed.store(false);
	bHandedBack.store(false);
	bSteppingForPush.store(false);
	bNoSlipMentioned = false;
	bForwardMocap.store(true);
	// A fresh object, not a reset of the old one: see the member's note --
	// a retire still in flight from the previous installation holds the old
	// one, and restarting the counter in place would let its ticket collide
	// with this session's first request.
	ResyncState = MakeShared<FResyncState, ESPMode::ThreadSafe>();
	bPipelineActive = URammsNewtonPhysicsSettings::Get().bPipelineSteps;
	bPendingStepHadMocap = false;
	StepCounter.store(0);
	{
		// Belongs to the installation that wrote it. Carried across an
		// uninstall into a new session with the same nq, it would be compared
		// against the previous run's state and request a needless sync on the
		// very first step. Empty means "the first Advanced() establishes it".
		FScopeLock Lock(&LastWrittenMutex);
		LastWrittenQpos.Reset();
	}
	HzWindowStart = FPlatformTime::Seconds();
	HzWindowStartCount = 0;

	// Runs on URLab's physics thread, inside CallbackMutex. It must never
	// call back into Set/ClearCustomStepHandler (self-deadlock) — failures
	// raise bStepFailed and Tick services them on the game thread.
	//
	// Pipelined mode: each invocation first collects the
	// PREVIOUS step's reply (usually already arrived — the worker computed it
	// during UE's frame) and writes it back, then sends the next request with
	// the CURRENT ctrl/mocap. The written-back state is one model timestep
	// stale; time still advances exactly one step per invocation, so URLab's
	// accumulator bookkeeping is unchanged. The very first invocation after
	// install has nothing to collect and steps locally once to prime the
	// pipeline (the next writeback overwrites the full state anyway).
	Engine->SetCustomStepHandler(
		[this, Engine](mjModel* Model, mjData* Data) -> bool {
			// Beta's contract: return true iff this call advanced sim state,
			// and fire OnPostStep ourselves — the engine loop only does that
			// for the plain mj_step path, so a handler that stays silent
			// leaves recorders and replay never notified. Every path below
			// advances, either through Newton or the mj_step fallback.
			const auto Advanced = [this, Engine, Model, Data]() -> bool {
				// Re-baseline on every exit, not just the writeback: the
				// mj_step fallbacks move qpos too, and leaving the baseline
				// stale makes the external-edit check below fire on our own
				// output — which loops resync -> fallback -> resync and stops
				// the sim advancing at all.
				{
					FScopeLock Lock(&LastWrittenMutex);
					LastWrittenQpos.SetNumUninitialized(Model->nq, EAllowShrinking::No);
					FMemory::Memcpy(LastWrittenQpos.GetData(), Data->qpos, Model->nq * sizeof(double));
				}
				if (Engine->OnPostStep)
				{
					Engine->OnPostStep(Model, Data);
				}
				return true;
			};

			// Detect external state changes FIRST, before deciding whether to
			// talk to the worker. This used to sit below the fallback guard,
			// where a discontinuity arriving while a resync was already
			// pending was never detected at all: the guard short-circuited and
			// re-armed LastSteppedTime against the local step, so the jump was
			// forgotten. A reset landing mid-restore therefore left the engine
			// at t=0, the worker on its old state, and the next writeback
			// pushing the pre-reset pose back in -- the exact failure this
			// component's resync path exists to prevent.
			//
			// Detecting up here costs one comparison on the fallback path and
			// makes the request survive to be serviced.

			// A reset puts time back to ~0; a snapshot restore jumps it
			// arbitrarily. URLab applies both inside this same physics
			// iteration before the handler runs, so mjData is already in the
			// new state here. Any pipelined request still in flight is drained
			// (and discarded) by the resync RPC itself.
			const double Prev = ResyncState->LastSteppedTime.load();
			if (Prev >= 0.0 && !FMath::IsNearlyEqual(Data->time, Prev, Model->opt.timestep * 0.5))
			{
				RaiseResync(Data->time < Model->opt.timestep * 0.5 ? EResyncRequest::Reset
																   : EResyncRequest::SetState);
			}
			else
			{
				// A keyframe reset, a Blueprint pose write or anything else
				// that edits qpos without touching time slips past the check
				// above: it leaves d->time exactly where our last writeback put
				// it. Left undetected the next writeback simply overwrites the
				// edit, so the pose silently snaps back and the caller is told
				// nothing. Comparing against what we last wrote is the cheap
				// way to notice, and it cannot false-positive on our own
				// output -- Advanced() re-baselines it on every step, local
				// fallback steps included.
				FScopeLock Lock(&LastWrittenMutex);
				if (LastWrittenQpos.Num() == Model->nq)
				{
					for (int32 i = 0; i < Model->nq; ++i)
					{
						if (!FMath::IsNearlyEqual(Data->qpos[i], LastWrittenQpos[i], 1e-9))
						{
							RaiseResync(EResyncRequest::SetState);
							break;
						}
					}
				}
			}

			// Has anything braked, stopped or limited the robot since the last
			// step? The pre-step callbacks that do have just run, so taking the
			// step here in MuJoCo is what lets the brake act in time; the game
			// thread then retires the handler.
			if (Model == ExpectedModel.load() && !bStepFailed.load())
			{
				const FString Edit = Guard->FindEdit(Model, Data);
				if (!Edit.IsEmpty())
				{
					SetStatus(HandBackReason(Edit));
					bHandedBack.store(true);
					bStepFailed.store(true);
				}
				else if (!bNoSlipMentioned && Guard->NoSlipRaised(Model))
				{
					bNoSlipMentioned = true;
					UE_LOG(LogRammsNewton, Warning,
						TEXT("[NewtonSolver] The scene asks for MuJoCo's noslip pass, which Newton does not have: ")
							TEXT("what is parked or held may creep"));
				}
			}

			// Nor is the worker sent the forces applied to bodies and joints.
			// Those come and go (a mouse drag, a shove), so MuJoCo takes the
			// steps that have one and the worker is brought up to date after.
			if (FRammsNewtonModelGuard::HasAppliedForce(Model, Data))
			{
				if (!bStepFailed.load() && !bSteppingForPush.exchange(true))
				{
					SetStatus(TEXT("A body is being pushed: MuJoCo steps until it no longer is"));
				}
				mj_step(Model, Data);
				ResyncState->LastSteppedTime.store(Data->time);
				return Advanced();
			}
			if (bSteppingForPush.exchange(false))
			{
				RaiseResync(EResyncRequest::SetState);
			}

			if (Model != ExpectedModel.load() || bStepFailed.load() || !Client.IsValid()
				|| ResyncKind(ResyncState->Pending.load()) != EResyncRequest::None)
			{
				mj_step(Model, Data);
				// Every local step has to move the baseline, or servicing a
				// resync leaves a trail of "unexplained" time jumps behind it
				// and the next call reads our own step as a fresh external
				// jump -- a self-sustaining loop.
				ResyncState->LastSteppedTime.store(Data->time);
				return Advanced();
			}

			// ---- collect the previous pipelined step, if any ----
			bool bWroteBack = false;
			if (bPipelineActive && Client->HasPendingStep())
			{
				FRammsNewtonStepResult Result;
				FString				   Error;
				if (!Client->StepCollect(Result, Error))
				{
					// The solver's internal re-export can change nmocap; drop
					// mocap forwarding rather than the whole backend.
					if (bPendingStepHadMocap && Error.Contains(TEXT("mocap")))
					{
						UE_LOG(LogRammsNewton, Warning,
							TEXT("[NewtonSolver] Worker rejected mocap data (%s) — mocap forwarding disabled"),
							*Error);
						bForwardMocap.store(false);
						// The worker rejected the request before it stepped, so
						// it is now a step behind the engine we are about to
						// advance locally. Resume only after pushing state, or
						// the next reply pairs a stale pose with a newer time.
						RaiseResync(EResyncRequest::SetState);
						mj_step(Model, Data);
						ResyncState->LastSteppedTime.store(Data->time);
						return Advanced();
					}
					SetStatus(FString::Printf(TEXT("Step failed: %s"), *Error));
					bStepFailed.store(true);
					mj_step(Model, Data);
					return Advanced();
				}
				if (!ValidateAndWriteback(Model, Data, Result))
				{
					mj_step(Model, Data);
					return Advanced();
				}
				bWroteBack = true;
			}

			CtrlScratch.SetNum(Model->nu, EAllowShrinking::No);
			if (Model->nu > 0)
			{
				FMemory::Memcpy(CtrlScratch.GetData(), Data->ctrl, Model->nu * sizeof(double));
			}

			MocapPosScratch.Reset();
			MocapQuatScratch.Reset();
			if (bForwardMocap.load() && Model->nmocap > 0 && ModelInfo.Nmocap == Model->nmocap)
			{
				MocapPosScratch.Append(Data->mocap_pos, Model->nmocap * 3);
				MocapQuatScratch.Append(Data->mocap_quat, Model->nmocap * 4);
			}

			if (bPipelineActive)
			{
				FString Error;
				if (!Client->StepBegin(CtrlScratch, MocapPosScratch, MocapQuatScratch, 1, Error))
				{
					SetStatus(FString::Printf(TEXT("Step send failed: %s"), *Error));
					bStepFailed.store(true);
					if (!bWroteBack)
					{
						mj_step(Model, Data);
					}
					return Advanced();
				}
				bPendingStepHadMocap = MocapPosScratch.Num() > 0;
				if (!bWroteBack)
				{
					// Prime the pipeline: keep the sim advancing this call; the
					// next writeback fully overwrites qpos/qvel/act anyway.
					mj_step(Model, Data);
				}
				ResyncState->LastSteppedTime.store(Data->time);
				StepCounter.fetch_add(1);
				return Advanced();
			}

			// ---- synchronous exchange (bPipelineSteps off) ----
			FRammsNewtonStepResult Result;
			FString				   Error;
			if (!Client->Step(CtrlScratch, MocapPosScratch, MocapQuatScratch, 1, Result, Error))
			{
				if (MocapPosScratch.Num() > 0 && Error.Contains(TEXT("mocap")))
				{
					UE_LOG(LogRammsNewton, Warning,
						TEXT("[NewtonSolver] Worker rejected mocap data (%s) — mocap forwarding disabled"),
						*Error);
					bForwardMocap.store(false);
					// As above: rejected before the worker stepped, so it is a
					// step behind. Push state before resuming.
					RaiseResync(EResyncRequest::SetState);
					mj_step(Model, Data);
					ResyncState->LastSteppedTime.store(Data->time);
					return Advanced();
				}
				SetStatus(FString::Printf(TEXT("Step failed: %s"), *Error));
				bStepFailed.store(true);
				mj_step(Model, Data);
				return Advanced();
			}
			if (!ValidateAndWriteback(Model, Data, Result))
			{
				mj_step(Model, Data);
				return Advanced();
			}
			ResyncState->LastSteppedTime.store(Data->time);
			StepCounter.fetch_add(1);
			return Advanced();
		});

	bHandlerInstalled = true;
	SetStatus(FString::Printf(
		TEXT("Newton stepping active (%s, nq=%d nu=%d, %s)"), *ModelInfo.Solver, ModelInfo.Nq,
		ModelInfo.Nu, bPipelineActive ? TEXT("pipelined") : TEXT("synchronous")));
}

bool URammsNewtonSolverComponent::ValidateAndWriteback(
	mjModel_* Model, mjData_* Data, const FRammsNewtonStepResult& Result)
{
	// act is part of the state, not an optional extra: accepting a reply whose
	// act is missing or the wrong length and then leaving Data->act alone pairs
	// the worker's qpos/qvel with this side's stale activation.
	if (Result.Qpos.Num() != Model->nq || Result.Qvel.Num() != Model->nv
		|| Result.Act.Num() != Model->na)
	{
		SetStatus(FString::Printf(
			TEXT("Step reply layout mismatch (qpos %d vs nq %d, qvel %d vs nv %d, act %d vs na %d)"),
			Result.Qpos.Num(), Model->nq, Result.Qvel.Num(), Model->nv, Result.Act.Num(), Model->na));
		bStepFailed.store(true);
		return false;
	}

	// Never write a diverged solver state into URLab: NaN qpos would
	// propagate through mj_forward into every sensor/publisher and
	// leave nothing for the local fallback to resume from.
	bool bFinite = true;
	for (double Value : Result.Qpos)
	{
		bFinite &= FMath::IsFinite(Value);
	}
	for (double Value : Result.Qvel)
	{
		bFinite &= FMath::IsFinite(Value);
	}
	// act is copied into mjData alongside qpos/qvel, so a NaN activation poisons
	// the dynamics just as surely; checking only the other two would let it past
	// a function whose whole job is to refuse a diverged state.
	for (double Value : Result.Act)
	{
		bFinite &= FMath::IsFinite(Value);
	}
	if (!bFinite)
	{
		SetStatus(TEXT("Worker returned non-finite state (solver diverged)"));
		bStepFailed.store(true);
		return false;
	}

	FMemory::Memcpy(Data->qpos, Result.Qpos.GetData(), Model->nq * sizeof(double));
	FMemory::Memcpy(Data->qvel, Result.Qvel.GetData(), Model->nv * sizeof(double));
	if (Model->na > 0)
	{
		FMemory::Memcpy(Data->act, Result.Act.GetData(), Model->na * sizeof(double));
	}
	Data->time += Model->opt.timestep;
	ResyncState->LastSteppedTime.store(Data->time);

	// Recompute all derived quantities (sites, sensors, contacts) at
	// Newton's state so URLab's sensors/publishers stay consistent.
	mj_forward(Model, Data);
	return true;
}

void URammsNewtonSolverComponent::UninstallHandler()
{
	if (UMjPhysicsEngine* Engine = BoundEngine.Get())
	{
		// Takes CallbackMutex internally, so returning guarantees no step
		// handler invocation (which captures `this`) is still running.
		Engine->ClearCustomStepHandler();
	}
	bHandlerInstalled = false;
	BoundEngine = nullptr;
	ExpectedModel.store(nullptr);
}
