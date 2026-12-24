// Copyright RAMMP. All Rights Reserved.

#include "Misc/AutomationTest.h"
#include "RammsNewtonModelGuard.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
	const char* const Cart = R"(
		<mujoco>
		  <worldbody>
		    <geom name="floor" type="plane" size="1 1 1"/>
		    <body name="cart" pos="0 0 0.1">
		      <freejoint name="cart_free"/>
		      <geom name="deck" type="box" size="0.1 0.1 0.05"/>
		      <body name="wheel">
		        <joint name="drive" type="hinge" axis="0 1 0" damping="0.1"/>
		        <geom name="tyre" type="cylinder" size="0.05 0.01"/>
		      </body>
		    </body>
		  </worldbody>
		  <equality><weld name="grasp" body1="cart" body2="world" active="false"/></equality>
		  <actuator><motor name="drive_motor" joint="drive" ctrlrange="-1 1"/></actuator>
		</mujoco>)";
} // namespace

/**
 * Newton must not be left stepping a robot whose brakes it is not told about:
 * each edit RAMMS makes to the running model is found and named, and the model
 * put back as it was is again no edit.
 */
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsNewtonModelGuardTest, "Ramms.Newton.ModelGuard",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FRammsNewtonModelGuardTest::RunTest(const FString&)
{
	char	 Error[512] = { 0 };
	mjSpec*	 Spec = mj_parseXMLString(Cart, nullptr, Error, sizeof(Error));
	mjModel* M = Spec ? mj_compile(Spec, nullptr) : nullptr;
	mjData*	 D = M ? mj_makeData(M) : nullptr;
	if (!TestNotNull(FString::Printf(TEXT("The cart compiles (%s)"), UTF8_TO_TCHAR(Error)), D))
	{
		mj_deleteModel(M);
		mj_deleteSpec(Spec);
		return false;
	}

	FRammsNewtonModelGuard Guard;
	Guard.Capture(M);
	mj_step(M, D);
	TestEqual(TEXT("Stepping edits nothing"), Guard.FindEdit(M, D), FString());

	const int32 Dof = M->jnt_dofadr[mj_name2id(M, mjOBJ_JOINT, "drive")];
	const int32 Tyre = mj_name2id(M, mjOBJ_GEOM, "tyre");

	const auto Check = [&](const TCHAR* What, TFunctionRef<void()> Edit, TFunctionRef<void()> Restore, const TCHAR* Expected) {
		Edit();
		TestEqual(What, Guard.FindEdit(M, D), FString(Expected));
		Restore();
		TestEqual(FString::Printf(TEXT("%s, undone"), What), Guard.FindEdit(M, D), FString());
	};

	const mjtNum Loss = M->dof_frictionloss[Dof];
	Check(
		TEXT("A brake"), [&] { M->dof_frictionloss[Dof] = 40.0; }, [&] { M->dof_frictionloss[Dof] = Loss; },
		TEXT("joint 'drive': friction, which is how a brake holds"));
	Check(
		TEXT("A torque limit"), [&] { M->actuator_forcelimited[0] = 1; }, [&] { M->actuator_forcelimited[0] = 0; },
		TEXT("actuator 'drive_motor': force limit"));
	const mjtNum Gain = M->actuator_gainprm[0];
	Check(
		TEXT("A stop"), [&] { M->actuator_gainprm[0] = 0.0; }, [&] { M->actuator_gainprm[0] = Gain; },
		TEXT("actuator 'drive_motor': drive law, as a stop or a hold changes it"));
	const mjtNum Grip = M->geom_friction[3 * Tyre];
	Check(
		TEXT("Friction"), [&] { M->geom_friction[3 * Tyre] = 0.1; }, [&] { M->geom_friction[3 * Tyre] = Grip; },
		TEXT("geom 'tyre': friction"));
	const mjtNum Down = M->opt.gravity[2];
	Check(
		TEXT("Gravity"), [&] { M->opt.gravity[2] = 0.0; }, [&] { M->opt.gravity[2] = Down; }, TEXT("gravity"));
	Check(
		TEXT("Physics switched off"), [&] { M->opt.disableflags |= mjDSBL_CONTACT; }, [&] { M->opt.disableflags &= ~mjDSBL_CONTACT; },
		TEXT("which parts of the physics are switched on"));
	const int Iterations = M->opt.iterations;
	Check(
		TEXT("The solver"), [&] { M->opt.iterations = Iterations + 1; }, [&] { M->opt.iterations = Iterations; },
		TEXT("the solver's settings"));
	Check(
		TEXT("A grasp"), [&] { D->eq_active[0] = 1; }, [&] { D->eq_active[0] = 0; },
		TEXT("constraint 'grasp': switched on"));

	// A parked robot raises this one, and it is no reason to stop.
	TestFalse(TEXT("No noslip pass"), Guard.NoSlipRaised(M));
	M->opt.noslip_iterations = 10;
	M->opt.noslip_tolerance = 1e-9;
	TestTrue(TEXT("A raised noslip pass is noticed"), Guard.NoSlipRaised(M));
	TestEqual(TEXT("A raised noslip pass is no edit"), Guard.FindEdit(M, D), FString());

	TestFalse(TEXT("Nothing pushes"), FRammsNewtonModelGuard::HasAppliedForce(M, D));
	D->xfrc_applied[2] = 5.0;
	TestFalse(TEXT("A force on the world pushes nothing"), FRammsNewtonModelGuard::HasAppliedForce(M, D));
	D->xfrc_applied[6 * mj_name2id(M, mjOBJ_BODY, "cart")] = 5.0;
	TestTrue(TEXT("A pushed body"), FRammsNewtonModelGuard::HasAppliedForce(M, D));
	mju_zero(D->xfrc_applied, 6 * M->nbody);
	D->qfrc_applied[Dof] = 1.0;
	TestTrue(TEXT("A pushed joint"), FRammsNewtonModelGuard::HasAppliedForce(M, D));

	mj_deleteData(D);
	mj_deleteModel(M);
	mj_deleteSpec(Spec);
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
