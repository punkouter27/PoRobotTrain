// Full-body UNITE brains in the twin. SIMULATION ONLY. See R1UniteBrain.h.
#include "R1UniteBrain.h"
#include "R1Twin.h"
#include "R1ArticulationBridge.h"
#include "R1PolicyComponent.h"
#include "R1SkillBrain.h"
#include "R1SkillLibrary.h"

#include "Dom/JsonObject.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "NNE.h"
#include "NNEModelData.h"
#include "NNERuntimeCPU.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "UObject/Package.h"
#include <cmath>

#if R1_WITH_URLAB && R1_URLAB_API_VERIFIED
#include "MuJoCo/Core/AMjManager.h"
#include "MuJoCo/Core/MjArticulation.h"
#include "MuJoCo/Core/MjPhysicsEngine.h"
#include <mujoco/mujoco.h>
#endif

namespace
{
	TSharedPtr<FJsonObject> ReadJson(const FString& Path)
	{
		FString Text;
		if (!FFileHelper::LoadFileToString(Text, *Path)) return nullptr;
		TSharedPtr<FJsonObject> O;
		return FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), O) ? O : nullptr;
	}

	FString Str(const FJsonObject& O, const TCHAR* K)
	{
		FString V;
		return O.TryGetStringField(K, V) ? V : FString();
	}

	FString Short(const FString& S) { return S.Left(16); }

	bool Range2(const FJsonObject& O, const TCHAR* K, double& Lo, double& Hi)
	{
		const TArray<TSharedPtr<FJsonValue>>* A = nullptr;
		if (!O.TryGetArrayField(K, A) || A->Num() != 2) return false;
		Lo = (*A)[0]->AsNumber();
		Hi = (*A)[1]->AsNumber();
		return true;
	}
}

// =====================================================================================================
// pure parts: runtime table, lock, R14/R41 verification, observation, action map
// =====================================================================================================

FString R1Unite::RepoRoot() { return FPaths::ConvertRelativePathToFull(FPaths::Combine(FPaths::ProjectDir(), TEXT(".."))); }
FString R1Unite::DefaultRegistryPath() { return FPaths::Combine(RepoRoot(), TEXT("agents/registry.json")); }
FString R1Unite::FRuntime::DefaultPath() { return FPaths::Combine(FPaths::ProjectConfigDir(), TEXT("UniteRuntime.json")); }
FString R1Unite::FLock::DefaultPath() { return FPaths::Combine(RepoRoot(), TEXT("contracts.lock.json")); }

R1Unite::FRuntime R1Unite::FRuntime::Load(const FString& Path)
{
	FRuntime R;
	const TSharedPtr<FJsonObject> J = ReadJson(Path);
	if (!J) { R.Error = FString::Printf(TEXT("cannot read %s (run scripts/gen_unite_runtime.py)"), *Path); return R; }
	R.Creature = Str(*J, TEXT("creature"));
	R.MuJoCo = Str(*J, TEXT("mujoco"));
	R.RootBody = Str(*J, TEXT("root_body"));
	R.StandWeld = Str(*J, TEXT("stand_weld"));
	const TSharedPtr<FJsonObject>* H = nullptr;
	if (J->TryGetObjectField(TEXT("hashes"), H))
	{
		R.InterfaceSha = Str(**H, TEXT("interface_sha256"));
		R.MorphologySha = Str(**H, TEXT("morphology_sha256"));
		R.PhysicsSha = Str(**H, TEXT("physics_sha256"));
	}
	J->TryGetNumberField(TEXT("n_obs"), R.NObs);
	J->TryGetNumberField(TEXT("n_action"), R.NAction);
	J->TryGetNumberField(TEXT("decimation"), R.Decimation);
	J->TryGetNumberField(TEXT("timestep"), R.Timestep);
	J->TryGetNumberField(TEXT("control_dt"), R.ControlDt);
	J->TryGetNumberField(TEXT("morphology_id"), R.MorphologyId);
	J->TryGetNumberField(TEXT("onehot_size"), R.OnehotSize);
	J->TryGetNumberField(TEXT("home_pelvis_z"), R.HomePelvisZ);
	double Lo = -5.0, Hi = 5.0;
	if (Range2(*J, TEXT("action_clip"), Lo, Hi)) { R.ActionClipLo = (float)Lo; R.ActionClipHi = (float)Hi; }
	const TSharedPtr<FJsonObject>* Slots = nullptr;
	if (J->TryGetObjectField(TEXT("slots"), Slots))
	{
		auto Slot = [&](const TCHAR* Name, FSlot& Out)
		{
			const TSharedPtr<FJsonObject>* S = nullptr;
			if (!(*Slots)->TryGetObjectField(Name, S)) return false;
			(*S)->TryGetNumberField(TEXT("start"), Out.Start);
			(*S)->TryGetNumberField(TEXT("size"), Out.Size);
			double Sc = 1.0;
			(*S)->TryGetNumberField(TEXT("scale"), Sc);
			Out.Scale = (float)Sc;
			return true;
		};
		const bool bSlots = Slot(TEXT("joint_pos_rel"), R.JointPosRel) && Slot(TEXT("joint_vel"), R.JointVel) && Slot(TEXT("prev_action"), R.PrevAction)
			&& Slot(TEXT("base_ang_vel"), R.BaseAngVel) && Slot(TEXT("projected_gravity"), R.ProjectedGravity)
			&& Slot(TEXT("velocity_commands"), R.VelocityCommands) && Slot(TEXT("gait_phase"), R.GaitPhase)
			&& Slot(TEXT("role_mask"), R.RoleMask) && Slot(TEXT("morphology_onehot"), R.MorphologyOnehot);
		if (!bSlots) { R.Error = TEXT("runtime table: an observation slot is missing"); return R; }
	}
	const TArray<TSharedPtr<FJsonValue>>* Roles = nullptr;
	if (!J->TryGetArrayField(TEXT("roles"), Roles) || Roles->Num() != MaxRoles)
	{
		R.Error = TEXT("runtime table: roles missing or not 28");
		return R;
	}
	for (int32 i = 0; i < MaxRoles; ++i)
	{
		const FJsonObject& O = *(*Roles)[i]->AsObject();
		R.Role[i] = FName(*Str(O, TEXT("role")));
		R.Joint[i] = Str(O, TEXT("joint")).IsEmpty() ? NAME_None : FName(*Str(O, TEXT("joint")));
		R.Actuator[i] = Str(O, TEXT("actuator")).IsEmpty() ? NAME_None : FName(*Str(O, TEXT("actuator")));
		auto F = [&O](const TCHAR* K) { double V = 0.0; O.TryGetNumberField(K, V); return (float)V; };
		R.Mask[i] = F(TEXT("mask"));
		R.Default[i] = F(TEXT("default"));
		R.Scale[i] = F(TEXT("action_scale"));
		R.SoftLo[i] = F(TEXT("soft_lo"));
		R.SoftHi[i] = F(TEXT("soft_hi"));
		R.Kp[i] = F(TEXT("kp"));
		R.Kd[i] = F(TEXT("kd"));
	}
	const bool bShape = R.NObs == MaxObs && R.NAction == MaxRoles && R.Decimation > 0
		&& FMath::IsNearlyEqual(R.Timestep * R.Decimation, R.ControlDt, 1e-9) && R.MorphologyOnehot.Start + R.MorphologyOnehot.Size == R.NObs;
	if (!bShape) { R.Error = TEXT("runtime table: not a 131 -> 28 interface at timestep x decimation = control_dt"); return R; }
	R.bValid = true;
	return R;
}

R1Unite::FLock R1Unite::FLock::Load(const FString& Path)
{
	FLock L;
	const TSharedPtr<FJsonObject> J = ReadJson(Path);
	const TSharedPtr<FJsonObject>* H = nullptr;
	if (!J || !J->TryGetObjectField(TEXT("hashes"), H)) return L;
	L.InterfaceSha = Str(**H, TEXT("interface_sha256"));
	L.MorphologySha = Str(**H, TEXT("morphology_sha256"));
	L.PhysicsSha = Str(**H, TEXT("physics_sha256"));
	L.MuJoCo = Str(*J, TEXT("mujoco"));
	L.bValid = !L.InterfaceSha.IsEmpty();
	return L;
}

FString R1Unite::FStatus::Summary() const
{
	if (!bAccepted) return FString::Printf(TEXT("REFUSED %s: %s"), *Name, Problems.Num() ? *Problems[0] : TEXT("not loaded"));
	return FString::Printf(TEXT("%s: tier %s, %s, %s%s"), *Name, *Tier, bOwn ? TEXT("own") : TEXT("foreign"),
		bPortable ? TEXT("PORTABLE") : TEXT("NOT PORTABLE"), bOverride ? TEXT(" -- SIM-ONLY OVERRIDE") : TEXT(""));
}

bool R1Unite::Verify(const FString& OnnxPath, const FRuntime& Rt, const FLock& Lock, const FString& RegistryPath,
	bool bAllowNonPortableSimOnly, FStatus& Out)
{
	Out = FStatus();
	Out.Path = OnnxPath;
	Out.Name = FPaths::GetBaseFilename(OnnxPath);
	TArray<FString>& P = Out.Problems;
	if (!Rt.bValid) P.Add(Rt.Error);
	if (!Lock.bValid) P.Add(TEXT("cannot read contracts.lock.json"));
	if (Rt.bValid && Lock.bValid && (Rt.InterfaceSha != Lock.InterfaceSha || Rt.MorphologySha != Lock.MorphologySha || Rt.PhysicsSha != Lock.PhysicsSha))
		P.Add(TEXT("UniteRuntime.json is stale against contracts.lock.json: run scripts/gen_unite_runtime.py"));
	if (!FPaths::FileExists(OnnxPath)) { P.Add(TEXT("no .onnx at that path")); return false; }
	const FString SidecarPath = FPaths::ChangeExtension(OnnxPath, TEXT("json"));
	const TSharedPtr<FJsonObject> Sc = ReadJson(SidecarPath);
	if (!Sc) { P.Add(TEXT("no sidecar beside the .onnx (R10)")); return false; }

	Out.Creature = Str(*Sc, TEXT("creature"));
	Sc->TryGetBoolField(TEXT("portable"), Out.bPortable);
	const TArray<TSharedPtr<FJsonValue>>* Np = nullptr;
	if (Sc->TryGetArrayField(TEXT("not_portable_reasons"), Np)) for (const TSharedPtr<FJsonValue>& V : *Np) Out.NotPortable.Add(V->AsString());

	if (Out.Creature != Rt.Creature) P.Add(FString::Printf(TEXT("sidecar creature '%s' is not %s"), *Out.Creature, *Rt.Creature));
	const struct { const TCHAR* Key; const FString& Locked; } Hashes[] = {
		{ TEXT("interface_sha256"), Lock.InterfaceSha }, { TEXT("morphology_sha256"), Lock.MorphologySha }, { TEXT("physics_sha256"), Lock.PhysicsSha } };
	for (const auto& H : Hashes)
	{
		const FString Got = Str(*Sc, H.Key);
		if (Got != H.Locked) P.Add(FString::Printf(TEXT("%s: sidecar %s, lock %s (R14)"), H.Key, *Short(Got), *Short(H.Locked)));
	}
	int32 NObs = -1, NAct = -1;
	Sc->TryGetNumberField(TEXT("n_obs"), NObs);
	Sc->TryGetNumberField(TEXT("n_action"), NAct);
	if (NObs != Rt.NObs || NAct != Rt.NAction) P.Add(FString::Printf(TEXT("sidecar io %d -> %d, contract %d -> %d"), NObs, NAct, Rt.NObs, Rt.NAction));
	if (Str(*Sc, TEXT("mujoco")) != Lock.MuJoCo) P.Add(FString::Printf(TEXT("sidecar mujoco %s != lock %s (R17)"), *Str(*Sc, TEXT("mujoco")), *Lock.MuJoCo));
	const FString FileSha = R1Skills::Sha256File(OnnxPath);
	if (!Str(*Sc, TEXT("policy_sha256")).Equals(FileSha, ESearchCase::IgnoreCase))
		P.Add(FString::Printf(TEXT("policy_sha256: sidecar %s, file %s (the .onnx changed after its sidecar was written)"), *Short(Str(*Sc, TEXT("policy_sha256"))), *Short(FileSha)));
	const FString CardPath = FPaths::ChangeExtension(OnnxPath, TEXT("")) + TEXT(".training.json");
	const FString CardSha = Str(*Sc, TEXT("training_card_sha256"));
	if (!CardSha.IsEmpty() && !R1Skills::Sha256File(CardPath).Equals(CardSha, ESearchCase::IgnoreCase))
		P.Add(TEXT("training card changed or missing since the sidecar was written"));
	if (const TSharedPtr<FJsonObject> Card = ReadJson(CardPath))
	{
		Out.Tier = Str(*Card, TEXT("tier"));
		const TSharedPtr<FJsonObject>* Skill = nullptr;
		if (Card->TryGetObjectField(TEXT("skill"), Skill))
		{
			double G = 0.0;
			if ((*Skill)->TryGetNumberField(TEXT("gait_period_s"), G) && G > 0.0) Out.GaitPeriodS = (float)G;
			const TSharedPtr<FJsonObject>* Ranges = nullptr;
			if ((*Skill)->TryGetObjectField(TEXT("command_ranges"), Ranges))
			{
				double Lo = 0, Hi = 0;
				if (Range2(**Ranges, TEXT("vx"), Lo, Hi)) { Out.CmdLo.X = Lo; Out.CmdHi.X = Hi; }
				if (Range2(**Ranges, TEXT("vy"), Lo, Hi)) { Out.CmdLo.Y = Lo; Out.CmdHi.Y = Hi; }
				if (Range2(**Ranges, TEXT("wz"), Lo, Hi)) { Out.CmdLo.Z = Lo; Out.CmdHi.Z = Hi; }
			}
		}
	}

	// R41: own = this repo's registry lists exactly these bytes
	if (const TSharedPtr<FJsonObject> Reg = ReadJson(RegistryPath))
	{
		const TArray<TSharedPtr<FJsonValue>>* Pol = nullptr;
		if (Reg->TryGetArrayField(TEXT("policies"), Pol))
			for (const TSharedPtr<FJsonValue>& V : *Pol)
			{
				const TSharedPtr<FJsonObject> O = V->AsObject();
				if (O.IsValid() && Str(*O, TEXT("sha256")).Equals(FileSha, ESearchCase::IgnoreCase)) Out.bOwn = true;
			}
	}
	if (!Out.bOwn && !Out.bPortable)
	{
		if (bAllowNonPortableSimOnly && P.Num() == 0) Out.bOverride = true;	// waives R41 only, never R14
		else
			P.Add(FString::Printf(TEXT("foreign brain is not portable (R41): %s"),
				Out.NotPortable.Num() ? *FString::Join(Out.NotPortable, TEXT("; ")) : TEXT("sidecar predates the training standard")));
	}
	Out.bAccepted = P.Num() == 0;
	return Out.bAccepted;
}

void R1Unite::BuildObs(const FRuntime& Rt, const double Q[MaxRoles], const double Dq[MaxRoles], const double W[4],
	const double PelvisAngVel[3], const float PrevAction[MaxRoles], const float Cmd[3], double GaitPhase, float* Out)
{
	for (int32 i = 0; i < Rt.NObs; ++i) Out[i] = 0.f;
	for (int32 i = 0; i < MaxRoles; ++i)
	{
		if (Rt.Mask[i] == 0.f || Rt.Joint[i].IsNone()) continue;	// masked roles stay exactly 0
		Out[Rt.JointPosRel.Start + i] = (float)(Q[i] - (double)Rt.Default[i]);
		Out[Rt.JointVel.Start + i] = (float)(Dq[i] * (double)Rt.JointVel.Scale);
		Out[Rt.PrevAction.Start + i] = PrevAction[i];
	}
	for (int32 k = 0; k < 3; ++k) Out[Rt.BaseAngVel.Start + k] = (float)(PelvisAngVel[k] * (double)Rt.BaseAngVel.Scale);
	// (0, 0, -1) in the pelvis frame: minus the third row of R(q), MuJoCo's quaternion-to-matrix rule
	const double w = W[0], x = W[1], y = W[2], z = W[3];
	const double n = w * w + x * x + y * y + z * z;
	const double s = n < 1e-12 ? 0.0 : 2.0 / n;
	Out[Rt.ProjectedGravity.Start + 0] = (float)(n < 1e-12 ? 0.0 : -(s * (x * z - y * w)));
	Out[Rt.ProjectedGravity.Start + 1] = (float)(n < 1e-12 ? 0.0 : -(s * (y * z + x * w)));
	Out[Rt.ProjectedGravity.Start + 2] = (float)(n < 1e-12 ? -1.0 : -(1.0 - s * (x * x + y * y)));
	for (int32 k = 0; k < 3; ++k) Out[Rt.VelocityCommands.Start + k] = Cmd[k];
	if (std::sqrt((double)Cmd[0] * Cmd[0] + (double)Cmd[1] * Cmd[1] + (double)Cmd[2] * Cmd[2]) >= 0.1)
	{
		Out[Rt.GaitPhase.Start] = (float)std::sin(2.0 * PI * GaitPhase);
		Out[Rt.GaitPhase.Start + 1] = (float)std::cos(2.0 * PI * GaitPhase);
	}
	for (int32 i = 0; i < MaxRoles; ++i) Out[Rt.RoleMask.Start + i] = Rt.Mask[i];
	if (Rt.MorphologyId >= 0 && Rt.MorphologyId < Rt.OnehotSize) Out[Rt.MorphologyOnehot.Start + Rt.MorphologyId] = 1.f;
}

void R1Unite::MapActions(const FRuntime& Rt, const float* A, float OutTargets[MaxRoles])
{
	for (int32 i = 0; i < MaxRoles; ++i)
	{
		if (Rt.Mask[i] == 0.f || Rt.Actuator[i].IsNone()) { OutTargets[i] = Rt.Default[i]; continue; }
		const float Ai = FMath::Clamp(A[i], Rt.ActionClipLo, Rt.ActionClipHi);
		OutTargets[i] = FMath::Clamp(Rt.Default[i] + Ai * Rt.Scale[i], Rt.SoftLo[i], Rt.SoftHi[i]);
	}
}

// =====================================================================================================
// the component
// =====================================================================================================

UR1UniteBrainComponent::UR1UniteBrainComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PrePhysics;
}

void UR1UniteBrainComponent::BeginPlay()
{
	Super::BeginPlay();
	bAllowNonPortable = FParse::Param(FCommandLine::Get(), TEXT("R1AllowNonPortable"));
	if (bAllowNonPortable)
		UE_LOG(LogR1Twin, Warning, TEXT("R1Unite: -R1AllowNonPortable is set: SIMULATION-ONLY developer override. A foreign brain that has not earned "
			"'portable' (R41) may run IN THIS TWIN for a preview. It changes no file and no robot path; the robot's deploy gate never sees it."));
	FString Path;
	if (FParse::Value(FCommandLine::Get(), TEXT("R1UniteBrain="), Path)) BrainPath = Path;
	bStartRequested = !BrainPath.IsEmpty();
}

void UR1UniteBrainComponent::EndPlay(const EEndPlayReason::Type Reason)
{
	if (bRunning) StopBrain();
	Super::EndPlay(Reason);
}

bool UR1UniteBrainComponent::EnsureBridge()
{
	if (Bridge && Bridge->IsConnected()) return true;
	FR1BridgeInitParams Params;
	for (int32 i = 0; i < R1Unite::MaxRoles; ++i)
		if (!Rt.Joint[i].IsNone() && !Rt.Actuator[i].IsNone()) { Params.JointNames.Add(Rt.Joint[i]); Params.ActuatorNames.Add(Rt.Actuator[i]); }
	Params.ArticulationActor = R1Urlab::FindArticulationActor(GetWorld(), ArticulationActorTag);
	Bridge = R1Urlab::CreateBridge(Params, /*bAllowMock*/ false);
	return Bridge && Bridge->IsConnected();
}

bool UR1UniteBrainComponent::ResolveIndices(FString& Why)
{
#if R1_WITH_URLAB && R1_URLAB_API_VERIFIED
	AAMjManager* M = AAMjManager::GetManager();
	UMjPhysicsEngine* E = M ? M->PhysicsEngine : nullptr;
	const mjModel* m = E ? E->GetModel() : nullptr;
	const AMjArticulation* Art = Cast<AMjArticulation>(R1Urlab::FindArticulationActor(GetWorld(), ArticulationActorTag));
	if (!m || !Art) { Why = TEXT("URLab has not compiled the R1 scene yet"); return false; }
	const FString Prefix = Art->GetPrefixForDiagnostics();
	auto Id = [m, &Prefix](mjtObj T, const FString& N) { return mj_name2id(m, T, TCHAR_TO_UTF8(*(Prefix + N))); };
	int32 Missing = 0;
	for (int32 i = 0; i < R1Unite::MaxRoles; ++i)
	{
		RoleQ[i] = RoleV[i] = RoleAct[i] = -1;
		if (Rt.Mask[i] == 0.f || Rt.Joint[i].IsNone()) continue;
		const int32 j = Id(mjOBJ_JOINT, Rt.Joint[i].ToString());
		const int32 a = Id(mjOBJ_ACTUATOR, Rt.Actuator[i].ToString());
		if (j < 0 || a < 0) { ++Missing; continue; }
		RoleQ[i] = m->jnt_qposadr[j];
		RoleV[i] = m->jnt_dofadr[j];
		RoleAct[i] = a;
	}
	const int32 Root = Id(mjOBJ_BODY, Rt.RootBody);
	RootQ = RootV = -1;
	if (Root >= 0 && m->body_jntnum[Root] > 0 && m->jnt_type[m->body_jntadr[Root]] == mjJNT_FREE)
	{
		RootQ = m->jnt_qposadr[m->body_jntadr[Root]];
		RootV = m->jnt_dofadr[m->body_jntadr[Root]];
	}
	WeldId = Rt.StandWeld.IsEmpty() ? -1 : Id(mjOBJ_EQUALITY, Rt.StandWeld);
	if (Missing || RootQ < 0) { Why = FString::Printf(TEXT("%d role joints/actuators not found in the scene; free root %s"), Missing, RootQ >= 0 ? TEXT("ok") : TEXT("missing")); return false; }
	return true;
#else
	Why = TEXT("this build has no URLab (R1_WITH_URLAB=0): a full-body brain needs the real articulation");
	return false;
#endif
}

bool UR1UniteBrainComponent::SetOffStand(bool bOff)
{
#if R1_WITH_URLAB && R1_URLAB_API_VERIFIED
	AAMjManager* M = AAMjManager::GetManager();
	UMjPhysicsEngine* E = M ? M->PhysicsEngine : nullptr;
	mjModel* m = E ? E->GetModel() : nullptr;
	mjData* d = E ? E->GetData() : nullptr;
	if (!m || !d) return false;
	{
		// the physics thread steps this mjData under CallbackMutex: take it (as FR1UrlabBridge::StartInEngineSession does)
		FScopeLock Lock(&E->CallbackMutex);
		if (WeldId >= 0) d->eq_active[WeldId] = bOff ? 0 : 1;
		for (int32 i = 0; i < R1Unite::MaxRoles; ++i)
		{
			const int32 a = RoleAct[i];
			if (a < 0) continue;
			mjtNum* G = m->actuator_gainprm + mjNGAIN * a;
			mjtNum* B = m->actuator_biasprm + mjNBIAS * a;
			if (bOff)
			{
				SavedGain[i][0] = G[0]; SavedGain[i][1] = B[1]; SavedGain[i][2] = B[2];
				G[0] = Rt.Kp[i]; B[1] = -Rt.Kp[i]; B[2] = -Rt.Kd[i];	// the contract's PD gains (the stand scene bakes passive legs)
			}
			else { G[0] = SavedGain[i][0]; B[1] = SavedGain[i][1]; B[2] = SavedGain[i][2]; }
		}
		if (bOff)
		{
			// on the floor at UNITE's stand pose: pelvis at the contract's home height, upright, joints at their defaults
			d->qpos[RootQ + 0] = 0.0; d->qpos[RootQ + 1] = 0.0; d->qpos[RootQ + 2] = Rt.HomePelvisZ;
			d->qpos[RootQ + 3] = 1.0; d->qpos[RootQ + 4] = 0.0; d->qpos[RootQ + 5] = 0.0; d->qpos[RootQ + 6] = 0.0;
			for (int32 k = 0; k < 6; ++k) d->qvel[RootV + k] = 0.0;
			for (int32 i = 0; i < R1Unite::MaxRoles; ++i)
				if (RoleQ[i] >= 0) { d->qpos[RoleQ[i]] = Rt.Default[i]; d->qvel[RoleV[i]] = 0.0; }
			for (int32 i = 0; i < R1Unite::MaxRoles; ++i) if (RoleAct[i] >= 0) d->ctrl[RoleAct[i]] = Rt.Default[i];
			mj_forward(m, d);
		}
	}
	if (!bOff && Bridge) Bridge->StartInEngineSession();	// back on the stand: home keyframe (takes the lock itself)
	return true;
#else
	return false;
#endif
}

void UR1UniteBrainComponent::PauseOtherBrains(bool bPause)
{
	if (bPause)
	{
		Paused.Reset();
		for (TObjectIterator<UActorComponent> It; It; ++It)
		{
			UActorComponent* C = *It;
			if (!C || C->GetWorld() != GetWorld() || C == this) continue;
			if (UR1SkillBrainComponent* S = Cast<UR1SkillBrainComponent>(C)) S->Stop();
			if (Cast<UR1SkillBrainComponent>(C) || Cast<UR1PolicyComponent>(C))
			{
				if (C->IsComponentTickEnabled()) { C->SetComponentTickEnabled(false); Paused.Add(C); }
			}
		}
	}
	else
	{
		for (const TWeakObjectPtr<UActorComponent>& C : Paused) if (C.IsValid()) C->SetComponentTickEnabled(true);
		Paused.Reset();
	}
}

bool UR1UniteBrainComponent::Start(const FString& OnnxPath)
{
	if (bRunning) StopBrain();
	const FString Path = FPaths::IsRelative(OnnxPath) ? FPaths::ConvertRelativePathToFull(FPaths::Combine(R1Unite::RepoRoot(), OnnxPath)) : OnnxPath;
	Rt = R1Unite::FRuntime::Load(R1Unite::FRuntime::DefaultPath());
	if (!R1Unite::Verify(Path, Rt, R1Unite::FLock::Load(R1Unite::FLock::DefaultPath()), R1Unite::DefaultRegistryPath(), bAllowNonPortable, Status))
	{
		UE_LOG(LogR1Twin, Error, TEXT("R1Unite: policy incompatible, refused %s: %s"), *Path, *FString::Join(Status.Problems, TEXT("; ")));
		return false;
	}
	if (Status.bOverride)
		UE_LOG(LogR1Twin, Warning, TEXT("R1Unite: SIM-ONLY OVERRIDE: running foreign NON-PORTABLE brain %s (tier %s) in the twin. Not for any robot."), *Status.Name, *Status.Tier);

	FString Why;
	if (!EnsureBridge() || !ResolveIndices(Why))
	{
		Status.bAccepted = false;
		Status.Problems.Add(Why.IsEmpty() ? FString(TEXT("no URLab articulation to drive (the mock bridge cannot run a full-body brain)")) : Why);
		UE_LOG(LogR1Twin, Error, TEXT("R1Unite: cannot run %s: %s"), *Status.Name, *Status.Problems.Last());
		return false;
	}
	TArray<uint8> Bytes;
	FFileHelper::LoadFileToArray(Bytes, *Path);
	UNNEModelData* Data = NewObject<UNNEModelData>(GetTransientPackage());
	Data->AddToRoot();
	Data->Init(TEXT("onnx"), Bytes);
	const TWeakInterfacePtr<INNERuntimeCPU> Runtime = UE::NNE::GetRuntime<INNERuntimeCPU>(TEXT("NNERuntimeORTCpu"));
	TSharedPtr<UE::NNE::IModelCPU> Model = Runtime.IsValid() ? Runtime->CreateModelCPU(Data) : nullptr;
	Net = Model ? Model->CreateModelInstanceCPU() : nullptr;
	Data->RemoveFromRoot();
	const uint32 Shape[] = { 1u, (uint32)Rt.NObs };
	if (!Net || Net->SetInputTensorShapes({ UE::NNE::FTensorShape::Make(Shape) }) != UE::NNE::EResultStatus::Ok)
	{
		Status.bAccepted = false;
		Status.Problems.Add(TEXT("NNERuntimeORTCpu could not run it as obs[1,131]"));
		Net.Reset();
		return false;
	}
	PauseOtherBrains(true);
	Bridge->SetInEngineControl(true);
	SetOffStand(true);
#if R1_WITH_URLAB && R1_URLAB_API_VERIFIED
	// the lab's first tick normally unpauses physics (FR1UrlabBridge::StartInEngineSession); it is paused for us here
	if (AAMjManager* M = AAMjManager::GetManager()) M->SetPaused(false);
#endif
	for (int32 i = 0; i < R1Unite::MaxRoles; ++i) { PrevAction[i] = Action[i] = 0.f; Targets[i] = Rt.Default[i]; }
	StartTime = GetWorld()->GetTimeSeconds();
	Accumulator = 0.f;
	Steps = Falls = 0;
	bDown = false;
	bRunning = true;
	UE_LOG(LogR1Twin, Log, TEXT("R1Unite: running %s off the stand at %.0f Hz (gait period %.2f s)"), *Status.Summary(), 1.0 / Rt.ControlDt, Status.GaitPeriodS);
	return true;
}

void UR1UniteBrainComponent::StopBrain()
{
	if (!bRunning) return;
	bRunning = false;
	Net.Reset();
	SetOffStand(false);
	PauseOtherBrains(false);
	UE_LOG(LogR1Twin, Log, TEXT("R1Unite: stopped; the R1 is back on its stand"));
}

void UR1UniteBrainComponent::ReadCommandInput()
{
	// the Walk tab's mapping: W/S or Up/Down forward, A/D sideways, Q/E or Left/Right turn; Shift = the full range
	Cmd[0] = Cmd[1] = Cmd[2] = 0.f;
	APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	if (!PC) return;
	auto Down = [PC](const FKey& A, const FKey& B) { return PC->IsInputKeyDown(A) || PC->IsInputKeyDown(B); };
	const float K = Down(EKeys::LeftShift, EKeys::RightShift) ? 1.f : 0.5f;
	const float Fwd = (Down(EKeys::W, EKeys::Up) ? 1.f : 0.f) - (Down(EKeys::S, EKeys::Down) ? 1.f : 0.f);
	const float Left = (PC->IsInputKeyDown(EKeys::A) ? 1.f : 0.f) - (PC->IsInputKeyDown(EKeys::D) ? 1.f : 0.f);
	const float Turn = (Down(EKeys::Q, EKeys::Left) ? 1.f : 0.f) - (Down(EKeys::E, EKeys::Right) ? 1.f : 0.f);
	auto Span = [](float V, double Lo, double Hi) { return (float)(V >= 0.f ? V * Hi : -V * Lo); };
	Cmd[0] = Span(Fwd, Status.CmdLo.X, Status.CmdHi.X) * K;
	Cmd[1] = Span(Left, Status.CmdLo.Y, Status.CmdHi.Y) * K;
	Cmd[2] = Span(Turn, Status.CmdLo.Z, Status.CmdHi.Z) * K;
}

void UR1UniteBrainComponent::PolicyStep()
{
#if R1_WITH_URLAB && R1_URLAB_API_VERIFIED
	AAMjManager* M = AAMjManager::GetManager();
	UMjPhysicsEngine* E = M ? M->PhysicsEngine : nullptr;
	const mjData* d = E ? E->GetData() : nullptr;
	if (!d) return;
	double Q[R1Unite::MaxRoles], Dq[R1Unite::MaxRoles], Quat[4], W[3];
	{
		FScopeLock Lock(&E->CallbackMutex);	// one consistent state (the physics thread steps under this lock)
		for (int32 i = 0; i < R1Unite::MaxRoles; ++i)
		{
			Q[i] = RoleQ[i] >= 0 ? d->qpos[RoleQ[i]] : 0.0;
			Dq[i] = RoleV[i] >= 0 ? d->qvel[RoleV[i]] : 0.0;
		}
		for (int32 k = 0; k < 4; ++k) Quat[k] = d->qpos[RootQ + 3 + k];
		for (int32 k = 0; k < 3; ++k) W[k] = d->qvel[RootV + 3 + k];	// free-joint angular velocity, body frame
		PelvisZ = (float)d->qpos[RootQ + 2];
	}
	const double T = GetWorld()->GetTimeSeconds() - StartTime;
	const double Phase = FMath::Fmod(T / (double)Status.GaitPeriodS, 1.0);
	R1Unite::BuildObs(Rt, Q, Dq, Quat, W, PrevAction, Cmd, Phase, Obs);
	const UE::NNE::FTensorBindingCPU In{ Obs, (uint64)Rt.NObs * sizeof(float) };
	const UE::NNE::FTensorBindingCPU Out{ Action, (uint64)Rt.NAction * sizeof(float) };
	const uint64 C0 = FPlatformTime::Cycles64();
	if (Net->RunSync({ In }, { Out }) != UE::NNE::EResultStatus::Ok) return;
	InferenceUs = (float)(FPlatformTime::ToMilliseconds64(FPlatformTime::Cycles64() - C0) * 1000.0);
	for (int32 i = 0; i < R1Unite::MaxRoles; ++i) { if (!std::isfinite(Action[i])) Action[i] = 0.f; PrevAction[i] = Action[i]; }	// raw output
	R1Unite::MapActions(Rt, Action, Targets);
	for (int32 i = 0; i < R1Unite::MaxRoles; ++i) if (RoleAct[i] >= 0) Bridge->SetActuatorTarget(Rt.Actuator[i], Targets[i]);
	++Steps;

	// R36 fall rule; a fallen R1 is set back on its feet after 2 s
	const double Gz = -(1.0 - 2.0 * (Quat[1] * Quat[1] + Quat[2] * Quat[2]));
	const bool bFallen = PelvisZ < 0.55 * Rt.HomePelvisZ || FMath::Abs(Gz) < 0.3;
	if (bFallen && !bDown) { bDown = true; ++Falls; DownSince = T; }
	if (bDown && T - DownSince > 2.0)
	{
		bDown = false;
		{
			FScopeLock Lock(&E->CallbackMutex);
			mjModel* m = E->GetModel();
			mjData* dw = E->GetData();
			dw->qpos[RootQ + 0] = 0.0; dw->qpos[RootQ + 1] = 0.0; dw->qpos[RootQ + 2] = Rt.HomePelvisZ;
			dw->qpos[RootQ + 3] = 1.0; dw->qpos[RootQ + 4] = 0.0; dw->qpos[RootQ + 5] = 0.0; dw->qpos[RootQ + 6] = 0.0;
			for (int32 k = 0; k < m->nv; ++k) dw->qvel[k] = 0.0;
			for (int32 i = 0; i < R1Unite::MaxRoles; ++i) if (RoleQ[i] >= 0) dw->qpos[RoleQ[i]] = Rt.Default[i];
			mj_forward(m, dw);
		}
		for (int32 i = 0; i < R1Unite::MaxRoles; ++i) PrevAction[i] = 0.f;
		StartTime = GetWorld()->GetTimeSeconds();
	}
#endif
}

void UR1UniteBrainComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	if (bStartRequested)
	{
		// wait for URLab to compile the scene, then start once (refusals are final until Start is called again)
		FString Why;
		Rt = R1Unite::FRuntime::Load(R1Unite::FRuntime::DefaultPath());
		if (!EnsureBridge() || !ResolveIndices(Why))
		{
			if (GetWorld()->GetTimeSeconds() < 30.0) return;
		}
		bStartRequested = false;
		Start(BrainPath);
	}
	if (!bRunning || !Net) return;
	if (Bridge->IsExternallyStepped()) { StopBrain(); return; }	// a Python client took URLab: let go
	ReadCommandInput();
	Accumulator += DeltaTime;
	int32 N = 0;
	while (Accumulator >= Rt.ControlDt && N < 4) { PolicyStep(); Accumulator -= (float)Rt.ControlDt; ++N; }
	if (Accumulator > 4.f * Rt.ControlDt) Accumulator = 0.f;	// hitch: drop the backlog

	// a status line every 5 s (what the panel shows), and -R1UniteShot: one engine-render screenshot after 3 s
	const double Now = GetWorld()->GetTimeSeconds();
	if (Now >= NextStatusLog)
	{
		NextStatusLog = Now + 5.0;
		UE_LOG(LogR1Twin, Log, TEXT("R1Unite status: %s | pelvis %.3f m, falls %d, %d policy steps, inference %.0f us, cmd %+.2f %+.2f %+.2f"),
			*Status.Summary(), PelvisZ, Falls, Steps, InferenceUs, Cmd[0], Cmd[1], Cmd[2]);
	}
	if (!bShotTaken && FParse::Param(FCommandLine::Get(), TEXT("R1UniteShot")) && Now - StartTime > 3.0)
	{
		bShotTaken = true;
		if (APlayerController* PC = GetWorld()->GetFirstPlayerController()) PC->ConsoleCommand(TEXT("HighResShot 1600x900 showui"));
	}
}
