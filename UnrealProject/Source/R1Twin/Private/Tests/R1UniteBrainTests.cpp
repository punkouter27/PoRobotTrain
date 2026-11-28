// Automation tests for the full-body UNITE brain path (R1UniteBrain.h). Run with the rest:
//   UnrealEditor-Cmd ... -ExecCmds="Automation RunTests R1Twin; Quit" (WITHOUT -nullrhi, AGENTS.md section 3).
// Synthetic brains are written under Saved/R1UniteTests (untracked); tests never write into tracked files.
#include "Misc/AutomationTest.h"
#include "R1UniteBrain.h"
#include "R1SkillLibrary.h"

#include "Dom/JsonObject.h"
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
	constexpr EAutomationTestFlags UniteFlags = EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter;

	FString TestDir()
	{
		const FString D = FPaths::ConvertRelativePathToFull(FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("R1UniteTests")));
		IFileManager::Get().MakeDirectory(*D, true);
		return D;
	}

	void WriteJson(const FString& Path, const TSharedRef<FJsonObject>& O)
	{
		FString S;
		FJsonSerializer::Serialize(O, TJsonWriterFactory<>::Create(&S));
		FFileHelper::SaveStringToFile(S, *Path);
	}

	/** Arbitrary .onnx bytes with a sidecar that is correct for them against the lock (Verify never parses the graph). */
	FString MakeBrain(const FString& Name, bool bPortable, const R1Unite::FLock& Lock, TFunctionRef<void(FJsonObject&)> Edit = [](FJsonObject&) {})
	{
		const FString Onnx = FPaths::Combine(TestDir(), Name + TEXT(".onnx"));
		TArray<uint8> Bytes;
		for (int32 i = 0; i < 512; ++i) Bytes.Add((uint8)(i * 13 + Name.Len()));
		FFileHelper::SaveArrayToFile(Bytes, *Onnx);
		TSharedRef<FJsonObject> Sc = MakeShared<FJsonObject>();
		Sc->SetStringField(TEXT("creature"), TEXT("unitree_r1_a5"));
		Sc->SetNumberField(TEXT("n_obs"), 131);
		Sc->SetNumberField(TEXT("n_action"), 28);
		Sc->SetStringField(TEXT("interface_sha256"), Lock.InterfaceSha);
		Sc->SetStringField(TEXT("morphology_sha256"), Lock.MorphologySha);
		Sc->SetStringField(TEXT("physics_sha256"), Lock.PhysicsSha);
		Sc->SetStringField(TEXT("mujoco"), Lock.MuJoCo);
		Sc->SetStringField(TEXT("policy_sha256"), R1Skills::Sha256File(Onnx));
		Sc->SetBoolField(TEXT("portable"), bPortable);
		Edit(*Sc);
		WriteJson(FPaths::ChangeExtension(Onnx, TEXT("json")), Sc);
		return Onnx;
	}

	bool Mentions(const R1Unite::FStatus& S, const TCHAR* What)
	{
		for (const FString& P : S.Problems) if (P.Contains(What)) return true;
		return false;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FR1UniteRuntimeMatchesLock, "R1Twin.Unite.RuntimeMatchesLock", UniteFlags)
bool FR1UniteRuntimeMatchesLock::RunTest(const FString&)
{
	const R1Unite::FRuntime Rt = R1Unite::FRuntime::Load(R1Unite::FRuntime::DefaultPath());
	const R1Unite::FLock Lock = R1Unite::FLock::Load(R1Unite::FLock::DefaultPath());
	TestTrue(FString::Printf(TEXT("UniteRuntime.json loads (%s)"), *Rt.Error), Rt.bValid);
	TestTrue(TEXT("contracts.lock.json loads"), Lock.bValid);
	TestEqual(TEXT("interface hash = lock"), Rt.InterfaceSha, Lock.InterfaceSha);
	TestEqual(TEXT("morphology hash = lock"), Rt.MorphologySha, Lock.MorphologySha);
	TestEqual(TEXT("physics hash = lock"), Rt.PhysicsSha, Lock.PhysicsSha);
	TestEqual(TEXT("131 obs"), Rt.NObs, 131);
	TestEqual(TEXT("28 actions"), Rt.NAction, 28);
	TestTrue(TEXT("50 Hz: timestep x decimation = control_dt"), FMath::IsNearlyEqual(Rt.Timestep * Rt.Decimation, Rt.ControlDt, 1e-9));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FR1UniteGoldenParity, "R1Twin.Unite.GoldenParity", UniteFlags)
bool FR1UniteGoldenParity::RunTest(const FString&)
{
	// scripts/gen_unite_runtime.py --golden converts UNITE's golden_role_obs.npz into this JSON (untracked)
	const FString Path = FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("UniteGolden/unitree_r1_a5.json"));
	FString Text;
	if (!FFileHelper::LoadFileToString(Text, *Path))
	{
		AddError(FString::Printf(TEXT("no golden at %s: run scripts/gen_unite_runtime.py --golden"), *Path));
		return false;
	}
	const R1Unite::FRuntime Rt = R1Unite::FRuntime::Load(R1Unite::FRuntime::DefaultPath());
	TSharedPtr<FJsonObject> J;
	FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), J);
	const TArray<TSharedPtr<FJsonValue>>* Samples = nullptr;
	if (!J || !J->TryGetArrayField(TEXT("samples"), Samples)) { AddError(TEXT("golden has no samples")); return false; }
	double Worst = 0.0;
	for (const TSharedPtr<FJsonValue>& V : *Samples)
	{
		const FJsonObject& S = *V->AsObject();
		double Q[R1Unite::MaxRoles] = {}, Dq[R1Unite::MaxRoles] = {}, Quat[4], W[3];
		float Prev[R1Unite::MaxRoles], Cmd[3], Out[R1Unite::MaxObs];
		const TSharedPtr<FJsonObject>& Jp = S.GetObjectField(TEXT("joint_pos"));
		const TSharedPtr<FJsonObject>& Jv = S.GetObjectField(TEXT("joint_vel"));
		for (int32 i = 0; i < R1Unite::MaxRoles; ++i)
			if (!Rt.Joint[i].IsNone())
			{
				Jp->TryGetNumberField(Rt.Joint[i].ToString(), Q[i]);
				Jv->TryGetNumberField(Rt.Joint[i].ToString(), Dq[i]);
			}
		const TArray<TSharedPtr<FJsonValue>>& Pq = S.GetArrayField(TEXT("pelvis_quat"));
		const TArray<TSharedPtr<FJsonValue>>& Pw = S.GetArrayField(TEXT("pelvis_angvel"));
		const TArray<TSharedPtr<FJsonValue>>& Pa = S.GetArrayField(TEXT("prev_action"));
		const TArray<TSharedPtr<FJsonValue>>& Pc = S.GetArrayField(TEXT("command"));
		const TArray<TSharedPtr<FJsonValue>>& Po = S.GetArrayField(TEXT("obs"));
		for (int32 k = 0; k < 4; ++k) Quat[k] = Pq[k]->AsNumber();
		for (int32 k = 0; k < 3; ++k) { W[k] = Pw[k]->AsNumber(); Cmd[k] = (float)Pc[k]->AsNumber(); }
		for (int32 k = 0; k < R1Unite::MaxRoles; ++k) Prev[k] = (float)Pa[k]->AsNumber();
		R1Unite::BuildObs(Rt, Q, Dq, Quat, W, Prev, Cmd, S.GetNumberField(TEXT("gait_phase")), Out);
		for (int32 k = 0; k < R1Unite::MaxObs; ++k) Worst = FMath::Max(Worst, FMath::Abs((double)Out[k] - Po[k]->AsNumber()));
	}
	AddInfo(FString::Printf(TEXT("%d golden states, worst |C++ - golden| = %.3g (tolerance 1e-5)"), Samples->Num(), Worst));
	TestEqual(TEXT("100 golden states"), Samples->Num(), 100);
	TestTrue(TEXT("the C++ 131 builder reproduces UNITE's golden to 1e-5"), Worst <= 1e-5);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FR1UniteActionMap, "R1Twin.Unite.ActionMap", UniteFlags)
bool FR1UniteActionMap::RunTest(const FString&)
{
	const R1Unite::FRuntime Rt = R1Unite::FRuntime::Load(R1Unite::FRuntime::DefaultPath());
	float A[R1Unite::MaxRoles], T[R1Unite::MaxRoles];
	for (int32 i = 0; i < R1Unite::MaxRoles; ++i) A[i] = 0.f;
	R1Unite::MapActions(Rt, A, T);
	bool bDefaults = true, bMasked = true, bClipped = true;
	for (int32 i = 0; i < R1Unite::MaxRoles; ++i) bDefaults &= FMath::IsNearlyEqual(T[i], Rt.Default[i]);
	for (int32 i = 0; i < R1Unite::MaxRoles; ++i) A[i] = 100.f;	// way past the contract's action clip (+-5)
	R1Unite::MapActions(Rt, A, T);
	for (int32 i = 0; i < R1Unite::MaxRoles; ++i)
	{
		if (Rt.Mask[i] == 0.f) { bMasked &= T[i] == Rt.Default[i]; continue; }
		const float Want = FMath::Clamp(Rt.Default[i] + Rt.ActionClipHi * Rt.Scale[i], Rt.SoftLo[i], Rt.SoftHi[i]);
		bClipped &= FMath::IsNearlyEqual(T[i], Want, 1e-6f) && T[i] <= Rt.SoftHi[i] + 1e-6f;
	}
	TestTrue(TEXT("zero action = the contract defaults"), bDefaults);
	TestTrue(TEXT("masked roles (toes) are held at default"), bMasked);
	TestTrue(TEXT("clip(default + clip(a, +-5) * scale, soft_lo, soft_hi)"), bClipped);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FR1UniteRefusal, "R1Twin.Unite.Refusal", UniteFlags)
bool FR1UniteRefusal::RunTest(const FString&)
{
	const R1Unite::FRuntime Rt = R1Unite::FRuntime::Load(R1Unite::FRuntime::DefaultPath());
	const R1Unite::FLock Lock = R1Unite::FLock::Load(R1Unite::FLock::DefaultPath());
	const FString Registry = R1Unite::DefaultRegistryPath();
	R1Unite::FStatus S;

	// R14: a corrupted sidecar is refused, and the sim-only override never waives R14
	const FString Bad = MakeBrain(TEXT("corrupt_sidecar"), true, Lock, [](FJsonObject& Sc) { Sc.SetStringField(TEXT("interface_sha256"), TEXT("deadbeef00000000")); });
	TestFalse(TEXT("corrupted interface_sha256: refused"), R1Unite::Verify(Bad, Rt, Lock, Registry, false, S));
	TestTrue(TEXT("...naming the hash"), Mentions(S, TEXT("interface_sha256")));
	TestFalse(TEXT("corrupted sidecar: refused even with -R1AllowNonPortable"), R1Unite::Verify(Bad, Rt, Lock, Registry, true, S));
	const FString Edited = MakeBrain(TEXT("edited_onnx"), true, Lock);
	TArray<uint8> B;
	FFileHelper::LoadFileToArray(B, *Edited);
	B[7] ^= 0xFF;
	FFileHelper::SaveArrayToFile(B, *Edited);
	TestFalse(TEXT("onnx edited after its sidecar: refused"), R1Unite::Verify(Edited, Rt, Lock, Registry, true, S));
	TestTrue(TEXT("...on policy_sha256"), Mentions(S, TEXT("policy_sha256")));

	// R41: a synthetic foreign brain that says portable:true is accepted as foreign
	const FString Portable = MakeBrain(TEXT("foreign_portable"), true, Lock);
	TestTrue(TEXT("foreign portable brain: accepted"), R1Unite::Verify(Portable, Rt, Lock, Registry, false, S) && !S.bOwn && S.bPortable && !S.bOverride);
	const FString NonPortable = MakeBrain(TEXT("foreign_dev"), false, Lock);
	TestFalse(TEXT("foreign non-portable brain: refused"), R1Unite::Verify(NonPortable, Rt, Lock, Registry, false, S));
	TestTrue(TEXT("...citing R41"), Mentions(S, TEXT("R41")));

	// the real thing: PoBoxUnreal's smoke footwork brain (foreign here, tier smoke, not portable)
	const FString PoBox = FPaths::ConvertRelativePathToFull(FPaths::Combine(R1Unite::RepoRoot(), TEXT("../PoBoxUnreal/training/models/footwork_r1_smoke/footwork_r1_smoke.onnx")));
	if (FPaths::FileExists(PoBox))
	{
		TestFalse(TEXT("PoBoxUnreal smoke brain without the override: refused (R41)"), R1Unite::Verify(PoBox, Rt, Lock, Registry, false, S));
		TestTrue(TEXT("...as foreign non-portable"), Mentions(S, TEXT("R41")) && !S.bOwn);
		AddInfo(FString::Printf(TEXT("PoBoxUnreal smoke brain refused: %s"), *S.Problems[0].Left(160)));
		TestTrue(TEXT("PoBoxUnreal smoke brain WITH -R1AllowNonPortable: accepted for the sim only"), R1Unite::Verify(PoBox, Rt, Lock, Registry, true, S) && S.bOverride);
		TestEqual(TEXT("...its card's gait period"), S.GaitPeriodS, 0.8f);
		TestEqual(TEXT("...its card's tier"), S.Tier, FString(TEXT("smoke")));
	}
	else
	{
		AddWarning(TEXT("PoBoxUnreal is not beside this checkout: the real-brain cases were skipped"));
	}
	return true;
}

#endif
