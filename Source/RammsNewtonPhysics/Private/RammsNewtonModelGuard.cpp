// Copyright RAMMP. All Rights Reserved.

#include "RammsNewtonModelGuard.h"

namespace
{
	/**
	 * Visit(What, Kind, Values, Items, PerItem) for each array that changes how
	 * the model moves. Kind names the items: a dof is named by its joint.
	 * Sizes and topology cannot change without a recompile, which rebinds the
	 * worker; colours, cameras and the like do not move anything.
	 *
	 * The ones RAMMS and URLab write while running come first, so that the
	 * reason given is the edit that was made and not a side effect of it.
	 */
	template <typename FVisit>
	void ForEachArray(const mjModel* M, FVisit&& Visit)
	{
		constexpr mjtObj Dof = mjOBJ_DOF;

		Visit(TEXT("friction, which is how a brake holds"), Dof, M->dof_frictionloss, M->nv, 1);
		Visit(TEXT("friction, which is how a brake holds"), Dof, M->dof_solref, M->nv, mjNREF);
		Visit(TEXT("friction, which is how a brake holds"), Dof, M->dof_solimp, M->nv, mjNIMP);
		Visit(TEXT("force limit"), mjOBJ_ACTUATOR, M->actuator_forcelimited, M->nactuator, 1);
		Visit(TEXT("force limit"), mjOBJ_ACTUATOR, M->actuator_forcerange, M->nactuator, 2);
		Visit(TEXT("drive law, as a stop or a hold changes it"), mjOBJ_ACTUATOR, M->actuator_gaintype, M->nactuator, 1);
		Visit(TEXT("drive law, as a stop or a hold changes it"), mjOBJ_ACTUATOR, M->actuator_biastype, M->nactuator, 1);
		Visit(TEXT("drive law, as a stop or a hold changes it"), mjOBJ_ACTUATOR, M->actuator_gainprm, M->nactuator, mjNGAIN);
		Visit(TEXT("drive law, as a stop or a hold changes it"), mjOBJ_ACTUATOR, M->actuator_biasprm, M->nactuator, mjNBIAS);
		Visit(TEXT("command range"), mjOBJ_ACTUATOR, M->actuator_ctrllimited, M->nu, 1);
		Visit(TEXT("command range"), mjOBJ_ACTUATOR, M->actuator_ctrlrange, M->nu, 2);
		Visit(TEXT("gear"), mjOBJ_ACTUATOR, M->actuator_gear, M->nout, 6);
		Visit(TEXT("friction"), mjOBJ_GEOM, M->geom_friction, M->ngeom, 3);

		Visit(TEXT("dynamics"), mjOBJ_ACTUATOR, M->actuator_dynprm, M->nactuator, mjNDYN);
		Visit(TEXT("activation range"), mjOBJ_ACTUATOR, M->actuator_actlimited, M->nactuator, 1);
		Visit(TEXT("activation range"), mjOBJ_ACTUATOR, M->actuator_actrange, M->nactuator, 2);

		Visit(TEXT("damping"), Dof, M->dof_damping, M->nv, 1);
		Visit(TEXT("armature"), Dof, M->dof_armature, M->nv, 1);
		Visit(TEXT("limits"), mjOBJ_JOINT, M->jnt_limited, M->njnt, 1);
		Visit(TEXT("limits"), mjOBJ_JOINT, M->jnt_range, M->njnt, 2);
		Visit(TEXT("limits"), mjOBJ_JOINT, M->jnt_solref, M->njnt, mjNREF);
		Visit(TEXT("limits"), mjOBJ_JOINT, M->jnt_solimp, M->njnt, mjNIMP);
		Visit(TEXT("force limit"), mjOBJ_JOINT, M->jnt_actfrclimited, M->njnt, 1);
		Visit(TEXT("force limit"), mjOBJ_JOINT, M->jnt_actfrcrange, M->njnt, 2);
		Visit(TEXT("spring"), mjOBJ_JOINT, M->jnt_stiffness, M->njnt, 1);
		Visit(TEXT("place"), mjOBJ_JOINT, M->jnt_pos, M->njnt, 3);
		Visit(TEXT("axis"), mjOBJ_JOINT, M->jnt_axis, M->njnt, 3);
		Visit(TEXT("joint springs' rest position"), mjOBJ_UNKNOWN, M->qpos_spring, M->nq, 1);

		Visit(TEXT("mass"), mjOBJ_BODY, M->body_mass, M->nbody, 1);
		Visit(TEXT("inertia"), mjOBJ_BODY, M->body_inertia, M->nbody, 3);
		Visit(TEXT("centre of mass"), mjOBJ_BODY, M->body_ipos, M->nbody, 3);
		Visit(TEXT("centre of mass"), mjOBJ_BODY, M->body_iquat, M->nbody, 4);
		Visit(TEXT("place"), mjOBJ_BODY, M->body_pos, M->nbody, 3);
		Visit(TEXT("place"), mjOBJ_BODY, M->body_quat, M->nbody, 4);
		Visit(TEXT("gravity compensation"), mjOBJ_BODY, M->body_gravcomp, M->nbody, 1);

		Visit(TEXT("what it collides with"), mjOBJ_GEOM, M->geom_contype, M->ngeom, 1);
		Visit(TEXT("what it collides with"), mjOBJ_GEOM, M->geom_conaffinity, M->ngeom, 1);
		Visit(TEXT("contact settings"), mjOBJ_GEOM, M->geom_condim, M->ngeom, 1);
		Visit(TEXT("contact settings"), mjOBJ_GEOM, M->geom_priority, M->ngeom, 1);
		Visit(TEXT("contact settings"), mjOBJ_GEOM, M->geom_solmix, M->ngeom, 1);
		Visit(TEXT("contact settings"), mjOBJ_GEOM, M->geom_solref, M->ngeom, mjNREF);
		Visit(TEXT("contact settings"), mjOBJ_GEOM, M->geom_solimp, M->ngeom, mjNIMP);
		Visit(TEXT("contact settings"), mjOBJ_GEOM, M->geom_margin, M->ngeom, 1);
		Visit(TEXT("contact settings"), mjOBJ_GEOM, M->geom_gap, M->ngeom, 1);
		Visit(TEXT("size"), mjOBJ_GEOM, M->geom_size, M->ngeom, 3);
		Visit(TEXT("place"), mjOBJ_GEOM, M->geom_pos, M->ngeom, 3);
		Visit(TEXT("place"), mjOBJ_GEOM, M->geom_quat, M->ngeom, 4);

		Visit(TEXT("settings"), mjOBJ_EQUALITY, M->eq_data, M->neq, mjNEQDATA);
		Visit(TEXT("settings"), mjOBJ_EQUALITY, M->eq_solref, M->neq, mjNREF);
		Visit(TEXT("settings"), mjOBJ_EQUALITY, M->eq_solimp, M->neq, mjNIMP);

		Visit(TEXT("limits"), mjOBJ_TENDON, M->tendon_limited, M->ntendon, 1);
		Visit(TEXT("limits"), mjOBJ_TENDON, M->tendon_range, M->ntendon, 2);
		Visit(TEXT("force limit"), mjOBJ_TENDON, M->tendon_actfrclimited, M->ntendon, 1);
		Visit(TEXT("force limit"), mjOBJ_TENDON, M->tendon_actfrcrange, M->ntendon, 2);
		Visit(TEXT("friction"), mjOBJ_TENDON, M->tendon_frictionloss, M->ntendon, 1);
		Visit(TEXT("damping"), mjOBJ_TENDON, M->tendon_damping, M->ntendon, 1);
		Visit(TEXT("spring"), mjOBJ_TENDON, M->tendon_stiffness, M->ntendon, 1);
		Visit(TEXT("spring"), mjOBJ_TENDON, M->tendon_lengthspring, M->ntendon, 2);
	}

	/** "joint 'drive_l'", "geom 12"; empty for what has no name of its own. */
	FString NameOf(const mjModel* M, mjtObj Kind, int32 Item)
	{
		if (Kind == mjOBJ_DOF)
		{
			Kind = mjOBJ_JOINT;
			Item = M->dof_jntid[Item];
		}
		const TCHAR* Label = Kind == mjOBJ_JOINT ? TEXT("joint")
			: Kind == mjOBJ_ACTUATOR			 ? TEXT("actuator")
			: Kind == mjOBJ_BODY				 ? TEXT("body")
			: Kind == mjOBJ_GEOM				 ? TEXT("geom")
			: Kind == mjOBJ_EQUALITY			 ? TEXT("constraint")
			: Kind == mjOBJ_TENDON				 ? TEXT("tendon")
												 : nullptr;
		if (!Label)
		{
			return FString();
		}
		const char* Name = mj_id2name(M, Kind, Item);
		return Name && *Name ? FString::Printf(TEXT("%s '%s'"), Label, UTF8_TO_TCHAR(Name))
							 : FString::Printf(TEXT("%s %d"), Label, Item);
	}

	/** What differs between two sets of options, noslip apart; null for nothing. */
	const TCHAR* FindOptionEdit(const mjOption& A, const mjOption& B)
	{
		if (FMemory::Memcmp(A.gravity, B.gravity, sizeof(A.gravity)) != 0)
		{
			return TEXT("gravity");
		}
		if (A.timestep != B.timestep)
		{
			return TEXT("the timestep");
		}
		if (A.disableflags != B.disableflags || A.enableflags != B.enableflags || A.disableactuator != B.disableactuator)
		{
			return TEXT("which parts of the physics are switched on");
		}
		// The rest as a block. No padding to trip over: the doubles come first
		// and the ints after them, and both sides come from the same compiler.
		mjOption Rest = A;
		Rest.noslip_iterations = B.noslip_iterations;
		Rest.noslip_tolerance = B.noslip_tolerance;
		const SIZE_T Used = STRUCT_OFFSET(mjOption, sdf_iterations) + sizeof(Rest.sdf_iterations);
		return FMemory::Memcmp(&Rest, &B, Used) != 0 ? TEXT("the solver's settings") : nullptr;
	}
} // namespace

void FRammsNewtonModelGuard::Capture(const mjModel* Model)
{
	Values.Reset();
	ForEachArray(Model, [this](const TCHAR*, mjtObj, const auto* Array, auto Items, int32 PerItem) {
		Values.Append(reinterpret_cast<const uint8*>(Array), static_cast<int32>(Items) * PerItem * sizeof(*Array));
	});
	Option = Model->opt;
}

FString FRammsNewtonModelGuard::FindEdit(const mjModel* Model, const mjData* Data) const
{
	FString		 Edit;
	const uint8* Was = Values.GetData();
	const uint8* End = Was + Values.Num();
	ForEachArray(Model, [&](const TCHAR* What, mjtObj Kind, const auto* Array, auto Items, int32 PerItem) {
		if (!Edit.IsEmpty())
		{
			return;
		}
		const int64 ItemBytes = PerItem * sizeof(*Array);
		const int64 Bytes = static_cast<int64>(Items) * ItemBytes;
		if (Was + Bytes > End)
		{
			Edit = TEXT("the size of the model");
			return;
		}
		if (Bytes > 0 && FMemory::Memcmp(Was, Array, Bytes) != 0)
		{
			const uint8* Now = reinterpret_cast<const uint8*>(Array);
			int32		 Item = 0;
			while (FMemory::Memcmp(Was + Item * ItemBytes, Now + Item * ItemBytes, ItemBytes) == 0)
			{
				++Item;
			}
			const FString Name = NameOf(Model, Kind, Item);
			Edit = Name.IsEmpty() ? FString(What) : FString::Printf(TEXT("%s: %s"), *Name, What);
			return;
		}
		Was += Bytes;
	});
	if (Edit.IsEmpty())
	{
		if (const TCHAR* What = FindOptionEdit(Model->opt, Option))
		{
			Edit = What;
		}
	}
	// Switched in mjData, so that a grasp can hold and let go.
	for (int32 Eq = 0; Edit.IsEmpty() && Data && Eq < Model->neq; ++Eq)
	{
		if ((Data->eq_active[Eq] != 0) != (Model->eq_active0[Eq] != 0))
		{
			Edit = FString::Printf(TEXT("%s: %s"), *NameOf(Model, mjOBJ_EQUALITY, Eq),
				Data->eq_active[Eq] ? TEXT("switched on") : TEXT("switched off"));
		}
	}
	return Edit;
}

bool FRammsNewtonModelGuard::HasAppliedForce(const mjModel* Model, const mjData* Data)
{
	// (The world body's are never applied.)
	for (int32 i = 6; i < 6 * Model->nbody; ++i)
	{
		if (Data->xfrc_applied[i] != 0.0)
		{
			return true;
		}
	}
	for (int32 i = 0; i < Model->nv; ++i)
	{
		if (Data->qfrc_applied[i] != 0.0)
		{
			return true;
		}
	}
	return false;
}
