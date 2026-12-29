#include "RobosimSpin.h"

#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "GameFramework/Actor.h"
#include "Materials/MaterialInstanceDynamic.h"

namespace
{
	constexpr double Seen = 30;  // rad/s; blades slower than this are drawn as they are. Rotors of Gazebo turn ten times slower than real ones
	constexpr int32 Rings = 16, Grid = 192;
}

FRobosimSpin::FRobosimSpin(AActor& InOwner, const FRobosimApi& InApi) : Owner(InOwner), Api(InApi)
{
	Material.Reset(LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Robosim/M_Swept.M_Swept")));
}

void FRobosimSpin::Add(uint64 Id, const rs_visual& Visual, UStaticMeshComponent* Part)
{
	FPart& One = Parts.Add(Id);
	One.Mesh = UTF8_TO_TCHAR(Visual.mesh), One.Submesh = UTF8_TO_TCHAR(Visual.submesh), One.bCentered = Visual.center_submesh;
	One.Blades = Part;
}

void FRobosimSpin::Forget(uint64 Id)
{
	if (const FPart* One = Parts.Find(Id); One && One->Haze.IsValid()) One->Haze->DestroyComponent();
	Parts.Remove(Id);
}

void FRobosimSpin::Turn(uint64 Id, int64 Time)
{
	FPart* One = Parts.Find(Id);
	if (!One || One->bNone || !One->Blades.IsValid()) return;
	UStaticMeshComponent& Blades = *One->Blades;
	const FQuat Now = Blades.GetComponentQuat();
	const double Passed = (Time - One->When) * 1e-9;
	if (Passed == 0) return;
	if (One->When && Passed > 0 && Passed < 0.2)
	{
		FVector Axis;
		double Angle;
		FQuat By = Now * One->Last.Inverse();
		By.EnforceShortestArcWith(FQuat::Identity);
		By.ToAxisAndAngle(Axis, Angle);
		// Seen many times in a second a fast one may look slow now and then.
		One->Fast = FMath::Abs(Angle) / Passed > Seen ? 12 : FMath::Max(One->Fast - 1, 0);
		if (One->Fast && !One->Haze.IsValid() && !Make(*One, Now.UnrotateVector(Axis))) One->bNone = true;
	}
	One->Last = Now, One->When = Time;
	if (!One->Haze.IsValid()) return;
	const bool bFast = One->Fast > 0;
	if (One->Haze->IsVisible() != bFast) One->Haze->SetVisibility(bFast), Blades.SetVisibility(!bFast);
	if (bFast) One->Haze->SetWorldTransform(One->In * FTransform(Now, Blades.GetComponentLocation()));
}

bool FRobosimSpin::Make(FPart& Part, const FVector& Axis)
{
	if (!Material.IsValid()) return false;
	char Err[256] = "";
	const rs_mesh* Mesh = Api.rs_mesh_load(TCHAR_TO_UTF8(*Part.Mesh), TCHAR_TO_UTF8(*Part.Submesh), Part.bCentered, Err, sizeof Err);
	if (!Mesh) return false;
	const FVector Scale = Part.Blades->GetComponentScale();
	const FVector Up = Axis.GetAbsMax() == FMath::Max3(Axis.X, Axis.Y, Axis.Z) ? Axis : -Axis;
	const FQuat Flat = FQuat::FindBetweenNormals(Up.GetSafeNormal(), FVector::ZAxisVector);
	TArray<FVector> Corners; // three for each triangle, the axis is z
	for (size_t S = 0; S < Mesh->submesh_count; ++S)
	{
		const rs_submesh& Sub = Mesh->submeshes[S];
		for (size_t I = 0; I < Sub.index_count; ++I)
		{
			const float* P = Sub.positions + 3 * Sub.indices[I];
			Corners.Add(Flat.RotateVector(FVector(P[0], -P[1], P[2]) * 100 * Scale));
		}
	}
	Api.rs_mesh_free(Mesh);
	double Radius = 0, Low = MAX_dbl, High = -MAX_dbl;
	FVector2D Middle(0, 0);
	for (const FVector& C : Corners)
		Radius = FMath::Max(Radius, C.Size2D()), Low = FMath::Min(Low, C.Z), High = FMath::Max(High, C.Z), Middle += FVector2D(C) / Corners.Num();
	// Blades reach out evenly from the axis and are flat.
	if (Corners.IsEmpty() || Radius < 0.5 || Middle.Size() > 0.15 * Radius || High - Low > 0.6 * Radius) return false;

	TBitArray<> Full(false, Grid * Grid);
	const double Cell = 2 * Radius / Grid;
	for (int32 T = 0; T + 2 < Corners.Num(); T += 3)
	{
		const FVector2D A(Corners[T]), B(Corners[T + 1]), C(Corners[T + 2]);
		const double Area = FVector2D::CrossProduct(B - A, C - A);
		if (FMath::Abs(Area) < 1e-9) continue;
		const auto To = [&](double V) { return FMath::Clamp(int32((V + Radius) / Cell), 0, Grid - 1); };
		for (int32 Y = To(FMath::Min3(A.Y, B.Y, C.Y)); Y <= To(FMath::Max3(A.Y, B.Y, C.Y)); ++Y)
			for (int32 X = To(FMath::Min3(A.X, B.X, C.X)); X <= To(FMath::Max3(A.X, B.X, C.X)); ++X)
			{
				const FVector2D P((X + 0.5) * Cell - Radius, (Y + 0.5) * Cell - Radius);
				const double U = FVector2D::CrossProduct(B - A, P - A) / Area, V = FVector2D::CrossProduct(P - A, C - A) / Area;
				if (U >= 0 && V >= 0 && U + V <= 1) Full[Y * Grid + X] = true;
			}
	}
	// The share of each ring that is blade is how much of the light behind it is kept.
	float Share[Rings];
	for (int32 R = 0; R < Rings; ++R)
	{
		int32 Many = 0;
		constexpr int32 Around = 360;
		for (int32 I = 0; I < Around; ++I)
		{
			const double Turn = 2 * PI * I / Around, Out = (R + 0.5) / Rings * Radius;
			const int32 X = int32((Out * FMath::Cos(Turn) + Radius) / Cell), Y = int32((Out * FMath::Sin(Turn) + Radius) / Cell);
			Many += Full[FMath::Min(Y, Grid - 1) * Grid + FMath::Min(X, Grid - 1)];
		}
		Share[R] = float(Many) / Around;
	}
	if (Share[Rings / 2] + Share[Rings * 3 / 4] > 0.9f) return false; // a wheel, a bell: turning, it looks as it does at rest

	UStaticMeshComponent* Haze = NewObject<UStaticMeshComponent>(&Owner);
	Haze->SetMobility(EComponentMobility::Movable);
	Haze->SetupAttachment(Owner.GetRootComponent());
	Haze->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Plane.Plane")));
	Haze->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Haze->SetCastShadow(false);
	UMaterialInstanceDynamic* Look = UMaterialInstanceDynamic::Create(Material.Get(), Haze);
	FLinearColor Color(0.2f, 0.2f, 0.2f);
	if (const UMaterialInstanceDynamic* Solid = Cast<UMaterialInstanceDynamic>(Part.Blades->GetMaterial(0)))
		Solid->GetVectorParameterValue(FHashedMaterialParameterInfo(TEXT("BaseColor")), Color);
	Look->SetVectorParameterValue(TEXT("BaseColor"), Color);
	for (int32 I = 0; I < Rings / 4; ++I)
		Look->SetVectorParameterValue(FName(*FString::Printf(TEXT("Share%d"), I)), FLinearColor(Share[4 * I], Share[4 * I + 1], Share[4 * I + 2], Share[4 * I + 3]));
	Haze->SetMaterial(0, Look);
	Haze->SetVisibility(false);
	Haze->RegisterComponent();
	Part.In = FTransform(Flat.Inverse(), Flat.UnrotateVector(FVector(0, 0, (Low + High) / 2)), FVector(2 * Radius / 100, 2 * Radius / 100, 1));
	Part.Haze = Haze;
	return true;
}
