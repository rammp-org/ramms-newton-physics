// Copyright RAMMP. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"

#include <mujoco/mujoco.h>

/**
 * The scene as the Newton worker was given it, and whether the engine is still
 * simulating that scene.
 *
 * The worker loads the model once and is sent controls and mocap poses from
 * then on. Anything that acts by editing mjModel while the simulation runs does
 * not reach it, and RAMMS's brakes, emergency stop, torque limits and stiffened
 * drives all work that way: with Newton stepping they reported themselves
 * applied and the chair rolled on. The handler asks this before every step and
 * hands the simulation back to MuJoCo on the first edit, in that same step.
 *
 * Holds no UObject, and FindEdit allocates only when it has something to say.
 */
class FRammsNewtonModelGuard
{
public:
	/** Remember Model as what the worker was given. */
	void Capture(const mjModel* Model);

	/**
	 * What makes Model behave differently from the captured one, by name
	 * ("joint 'drive_l': friction, which is how a brake holds"), or empty.
	 * A raised noslip pass is not one: see NoSlipRaised.
	 */
	FString FindEdit(const mjModel* Model, const mjData* Data) const;

	/** MuJoCo's noslip pass is on in Model and was not when captured. MuJoCo Warp
	 *  has none, so a held object or a parked robot may creep; nothing that
	 *  brakes or limits is lost with it. */
	bool NoSlipRaised(const mjModel* Model) const { return Model->opt.noslip_iterations > Option.noslip_iterations; }

	/** A force on a body or a joint for this step (a mouse drag, a push from
	 *  Blueprint), which the worker is not sent either. */
	static bool HasAppliedForce(const mjModel* Model, const mjData* Data);

private:
	/** Every array of the model that changes how it moves, one after another. */
	TArray<uint8> Values;
	mjOption	  Option = {};
};
