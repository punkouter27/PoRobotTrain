// Full-body UNITE brains in the twin (RULES.md R6-R9, R13, R14, R41). SIMULATION ONLY: the Unreal app never connects to
// the physical robot (AGENTS.md "Two clients, two jobs"), and nothing here writes a deploy.json, the registry or any file
// the robot path reads.
//
// A UNITE brain is a plain-MLP ONNX, obs[1,131] -> action[1,28], role-ordered, with a sidecar <brain>.json and a card
// <brain>.training.json beside it (e.g. one trained in PoBoxUnreal). It runs here only after:
//   R14  the sidecar's interface/morphology/physics sha256 equal contracts.lock.json (and the runtime table generated
//        from it, UnrealProject/Config/UniteRuntime.json), and policy_sha256 equals the file's SHA-256;
//   R41  a brain NOT listed (by sha256) in this repo's agents/registry.json is foreign, and a foreign brain loads only
//        if its sidecar says portable:true.
// -R1AllowNonPortable (sim-only developer override) lets a foreign non-portable brain run in the twin for a preview; it
// is logged as a warning on every load and shown in red on the panel. It changes nothing but this in-engine check.
//
// While a full-body brain runs, the R1 comes off its stand: the stand weld is released, every mapped actuator gets the
// contract's kp/kd (the stand scene bakes passive legs), and the R1 is set on the floor at UNITE's stand pose. Stopping
// puts the weld and the gains back and returns to the home keyframe. The Level 0 policy and the head-skill lab are paused
// meanwhile, so one brain owns the actuators.
#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "Templates/UniquePtr.h"
#include "R1UniteBrain.generated.h"

class IR1ArticulationBridge;
namespace UE::NNE { class IModelInstanceCPU; }

namespace R1Unite
{
	constexpr int32 MaxRoles = 28;
	constexpr int32 MaxObs = 131;

	/** UnrealProject/Config/UniteRuntime.json (scripts/gen_unite_runtime.py, from RobotControl/configs/contract.py). */
	struct R1TWIN_API FRuntime
	{
		FString Creature, InterfaceSha, MorphologySha, PhysicsSha, MuJoCo, RootBody, StandWeld;
		int32 NObs = 0, NAction = 0, Decimation = 0, MorphologyId = 0, OnehotSize = 0;
		double Timestep = 0.0, ControlDt = 0.0, HomePelvisZ = 0.0;
		float ActionClipLo = -5.f, ActionClipHi = 5.f;
		struct FSlot { int32 Start = 0, Size = 0; float Scale = 1.f; };
		FSlot JointPosRel, JointVel, PrevAction, BaseAngVel, ProjectedGravity, VelocityCommands, GaitPhase, RoleMask, MorphologyOnehot;
		FName Role[MaxRoles], Joint[MaxRoles], Actuator[MaxRoles];
		float Mask[MaxRoles] = {}, Default[MaxRoles] = {}, Scale[MaxRoles] = {}, SoftLo[MaxRoles] = {}, SoftHi[MaxRoles] = {};
		float Kp[MaxRoles] = {}, Kd[MaxRoles] = {};
		bool bValid = false;
		FString Error;

		static FRuntime Load(const FString& Path);
		static FString DefaultPath();
	};

	/** contracts.lock.json at the repo root. */
	struct R1TWIN_API FLock
	{
		FString InterfaceSha, MorphologySha, PhysicsSha, MuJoCo;
		bool bValid = false;
		static FLock Load(const FString& Path);
		static FString DefaultPath();
	};

	/** What the panel shows about a UNITE brain (loaded or refused). */
	struct R1TWIN_API FStatus
	{
		FString Path, Name, Tier = TEXT("none"), Creature;
		bool bAccepted = false;			// passed every check (or the sim-only override waived R41)
		bool bOwn = false;				// listed by sha256 in this repo's agents/registry.json
		bool bPortable = false;			// sidecar portable:true
		bool bOverride = false;			// accepted only because of -R1AllowNonPortable (sim only)
		float GaitPeriodS = 0.8f;		// card skill.gait_period_s (UNITE role_env / role_interface default 0.8)
		FVector CmdLo = FVector(-0.5, -0.3, -1.0), CmdHi = FVector(1.0, 0.3, 1.0);	// card skill.command_ranges
		TArray<FString> Problems;		// why it was refused
		TArray<FString> NotPortable;	// sidecar not_portable_reasons

		FString Summary() const;
	};

	/** R14 + R41 (no inference). Returns true when the brain may run in the twin. */
	R1TWIN_API bool Verify(const FString& OnnxPath, const FRuntime& Rt, const FLock& Lock, const FString& RegistryPath,
		bool bAllowNonPortableSimOnly, FStatus& Out);

	/** The 131 floats from raw role-ordered state (contract slot rules). Allocation-free. */
	R1TWIN_API void BuildObs(const FRuntime& Rt, const double Q[MaxRoles], const double Dq[MaxRoles], const double PelvisQuatWxyz[4],
		const double PelvisAngVel[3], const float PrevAction[MaxRoles], const float Cmd[3], double GaitPhase, float* Out);

	/** 28 raw actions -> joint targets: clip(default + clip(a, action_clip) * scale, soft_lo, soft_hi); masked: default. */
	R1TWIN_API void MapActions(const FRuntime& Rt, const float* Action, float OutTargets[MaxRoles]);

	R1TWIN_API FString RepoRoot();
	R1TWIN_API FString DefaultRegistryPath();
}

UCLASS(ClassGroup = (R1), meta = (BlueprintSpawnableComponent))
class R1TWIN_API UR1UniteBrainComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	UR1UniteBrainComponent();

	UPROPERTY(EditAnywhere, Category = "R1|Unite")
	FName ArticulationActorTag = TEXT("R1Articulation");

	/** Run this brain on Play (overridden by -R1UniteBrain=<path to .onnx>). Empty = idle until Start() is called. */
	UPROPERTY(EditAnywhere, Category = "R1|Unite")
	FString BrainPath;

	/** Load and start a brain. False (with Status.Problems) when it is refused; the R1 then stays on its stand. */
	bool Start(const FString& OnnxPath);
	/** Back on the stand: weld and gains restored, home keyframe, the other brains resume. */
	void StopBrain();

	bool IsRunning() const { return bRunning; }
	bool IsConfigured() const { return !Status.Path.IsEmpty(); }
	const R1Unite::FStatus& GetStatus() const { return Status; }
	FVector GetCommand() const { return FVector(Cmd[0], Cmd[1], Cmd[2]); }
	float GetPelvisZ() const { return PelvisZ; }
	int32 GetFalls() const { return Falls; }
	int32 GetSteps() const { return Steps; }
	float GetInferenceUs() const { return InferenceUs; }
	bool IsAllowNonPortableFlagSet() const { return bAllowNonPortable; }

	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

private:
	bool EnsureBridge();
	bool ResolveIndices(FString& Why);
	bool SetOffStand(bool bOff);
	void ReadCommandInput();
	void PolicyStep();
	void PauseOtherBrains(bool bPause);

	R1Unite::FRuntime Rt;
	R1Unite::FStatus Status;
	TUniquePtr<IR1ArticulationBridge> Bridge;
	TSharedPtr<UE::NNE::IModelInstanceCPU> Net;
	bool bRunning = false;
	bool bAllowNonPortable = false;
	bool bStartRequested = false;

	// mjModel indices (resolved once per start)
	int32 RoleQ[R1Unite::MaxRoles], RoleV[R1Unite::MaxRoles], RoleAct[R1Unite::MaxRoles];
	int32 RootQ = -1, RootV = -1, WeldId = -1;
	double SavedGain[R1Unite::MaxRoles][3];	// gainprm[0], biasprm[1], biasprm[2] of each mapped actuator, restored on stop

	float Obs[R1Unite::MaxObs] = {};
	float Action[R1Unite::MaxRoles] = {};
	float PrevAction[R1Unite::MaxRoles] = {};
	float Targets[R1Unite::MaxRoles] = {};
	float Cmd[3] = {};
	float Accumulator = 0.f;
	double StartTime = 0.0;
	float PelvisZ = 0.f;
	int32 Falls = 0, Steps = 0;
	bool bDown = false;
	double DownSince = 0.0;
	double NextStatusLog = 0.0;
	bool bShotTaken = false;
	float InferenceUs = 0.f;
	TArray<TWeakObjectPtr<UActorComponent>> Paused;
};
