#include "RobosimLightning.h"

#include "Components/DirectionalLightComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInstanceDynamic.h"

namespace
{
	constexpr double Lasts = 0.7;  // seconds

	/** A flash is three or four strokes through the same channel, each gone within some hundredths of a second. */
	double Brightness(int32 Which, double Age)
	{
		FRandomStream Random(Which * 7919 + 1);
		double Sum = 0, At = 0;
		for (int32 I = 0, Many = Random.RandRange(2, 4); I < Many; ++I)
		{
			if (Age >= At) Sum += (I ? 0.6 : 1.0) * FMath::Exp(-(Age - At) / 0.045);
			At += Random.FRandRange(0.05, 0.14);
		}
		return Sum;
	}
}

void FRobosimLightning::AddReferencedObjects(FReferenceCollector& Collector)
{
	Collector.AddReferencedObject(Bolt);
	Collector.AddReferencedObject(Glow);
	Collector.AddReferencedObject(Light);
}

void FRobosimLightning::Strike(int32 Which, const FVector& Foot, const FVector& Eye)
{
	if (!Bolt)
	{
		Bolt = NewObject<UInstancedStaticMeshComponent>(&Owner);
		Bolt->SetMobility(EComponentMobility::Movable);
		Bolt->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cylinder.Cylinder")));
		Glow = UMaterialInstanceDynamic::Create(LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Robosim/M_Glow.M_Glow")), &Owner);
		Bolt->SetMaterial(0, Glow);
		Bolt->SetCastShadow(false);
		Bolt->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Bolt->RegisterComponent();
		Light = NewObject<UDirectionalLightComponent>(&Owner);
		Light->SetMobility(EComponentMobility::Movable);
		Light->SetLightColor(FLinearColor(0.75f, 0.82f, 1.f));
		Light->SetAtmosphereSunLight(false);
		Light->SetForwardShadingPriority(-1);
		Light->RegisterComponent();
	}
	// From the cloud down in jumps of some ten metres, with branches that end in the air.
	FRandomStream Random(Which * 104729 + 3);
	TArray<FTransform> Pieces;
	const double Wide = FMath::Max((Eye - Foot).Size() * 0.0016, 25.0); // cm; as wide as it looks, since it outshines all
	const auto Piece = [&](const FVector& A, const FVector& B, double Width)
	{
		// The cylinder is one metre high and wide.
		Pieces.Add(FTransform(FRotationMatrix::MakeFromZ(B - A).ToQuat(), (A + B) / 2, FVector(Width / 100, Width / 100, (B - A).Size() / 100)));
	};
	const auto Walk = [&](FVector From, const FVector& To, double Width, int32 Steps, auto&& Self, int32 Depth) -> void
	{
		const FVector Way = (To - From) / Steps;
		FVector Off = FVector::ZeroVector, Old = From;
		for (int32 I = 1; I <= Steps; ++I)
		{
			const double Loose = Depth || I < Steps ? 1 : 0;
			Off = (Off * 0.85 + FVector(Random.FRandRange(-1, 1), Random.FRandRange(-1, 1), Random.FRandRange(-0.3, 0.3)) * Way.Size() * 0.55) * Loose;
			const FVector New = From + Way * I + Off;
			Piece(Old, New, Width * (Depth ? 1.0 - 0.7 * I / Steps : 1.0));
			if (Depth < 2 && I < Steps - 2 && Random.FRand() < (Depth ? 0.08 : 0.14))
			{
				const FVector Side(Random.FRandRange(-1, 1), Random.FRandRange(-1, 1), Random.FRandRange(-1.4, -0.5));
				const int32 Few = Random.RandRange(5, 14);
				Self(New, New + Side.GetSafeNormal() * Way.Size() * Few, Width * 0.45, Few, Self, Depth + 1);
			}
			Old = New;
		}
	};
	const FVector Top = Foot + FVector(Random.FRandRange(-350, 350), Random.FRandRange(-350, 350), CloudBase) * 100;
	Walk(Top, Foot, Wide, 60, Walk, 0);
	Bolt->ClearInstances();
	Bolt->AddInstances(Pieces, false, true);
}

void FRobosimLightning::Tick(const rs_environment& Now, const FVector& Eye)
{
	const bool bNow = Now.lightning != 0 && Now.lightning_age >= 0 && Now.lightning_age < Lasts;
	if (!bNow)
	{
		if (Bolt) Bolt->SetVisibility(false), Light->SetVisibility(false);
		Last = 0;
		Shine = 0;
		return;
	}
	FVector Foot = RobosimFrames::Position(Now.lightning_place); // the middle of it, where the thunder comes from
	Foot.Z = 0;
	for (int32 I = 0; I < Now.cloud_count; ++I)
		if (Now.clouds[I].level == 0 && Now.clouds[I].thick > 1500) CloudBase = Now.clouds[I].base + 100; // out of the thundercloud, not from below it
	if (Last != Now.lightning) Strike(Now.lightning, Foot, Eye);
	Last = Now.lightning;
	const double Strength = Brightness(Now.lightning, Now.lightning_age), Far = FMath::Max((Eye - Foot).Size() / 100, 200.0);
	// About ten thousand million candela from the whole channel. Rain and cloud scatter it forward, so more of it
	// arrives than of a sharp picture; that part comes from all of the sky.
	const double Left = FMath::Exp(-Now.extinction * Far), Lux = FMath::Min(1e10 / (Far * Far), 60000.0) * Strength * FMath::Pow(Left, 0.3);
	Light->SetIntensity(Lux);
	Shine = Lux * 0.25 / UE_PI;
	Light->SetWorldRotation((Eye - (Foot + FVector(0, 0, CloudBase * 60))).Rotation());
	Light->SetVisibility(Strength > 0.01);
	Glow->SetVectorParameterValue(TEXT("Color"), FLinearColor(0.8f, 0.88f, 1.f) * float(3e5 * Strength * FMath::Max(Left, 0.02)));
	Bolt->SetVisibility(Strength > 0.03);
}
