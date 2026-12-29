#include "RobosimParticles.h"

#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "MeshDescription.h"
#include "RobosimWorld.h"
#include "StaticMeshAttributes.h"

namespace
{
	constexpr int32 PuffValues = 8; // of one puff: colour, seed, age, width, height; as in make_materials.py
}

FRobosimParticles::FRobosimParticles(ARobosimWorld& InRobots, const FRobosimApi& InApi) : Robots(InRobots), Api(InApi) {}

FRobosimParticles::~FRobosimParticles()
{
	for (auto& [Id, Cloud] : Clouds)
		if (IsValid(Cloud.Part)) Cloud.Part->DestroyComponent();
}

void FRobosimParticles::AddReferencedObjects(FReferenceCollector& Collector)
{
	for (auto& [Id, Cloud] : Clouds)
	{
		Collector.AddReferencedObject(Cloud.Part);
		Collector.AddReferencedObject(Cloud.Material);
	}
	Collector.AddReferencedObject(Sheet);
}

void FRobosimParticles::Tick(const rs_world* World, const FVector& Eye)
{
	const rs_particle_set* Set = Api.rs_particles(World, Seen);
	if (!Set) return;
	Seen = Set->version;
	Count = 0;
	TSet<rs_id> Known;
	for (size_t I = 0; I < Set->count; ++I)
	{
		const rs_emitter& E = Set->emitters[I];
		Known.Add(E.id);
		Count += int32(E.count);
		Show(E, Clouds.FindOrAdd(E.id), Eye);
	}
	for (auto It = Clouds.CreateIterator(); It; ++It)
	{
		if (Known.Contains(It.Key())) continue;
		if (IsValid(It.Value().Part)) It.Value().Part->DestroyComponent();
		It.RemoveCurrent();
	}
	Api.rs_particles_free(Set);
}

void FRobosimParticles::Show(const rs_emitter& E, FCloud& To, const FVector& Eye)
{
	if (!To.Part)
	{
		if (!Sheet) MakeSheet();
		UMaterialInterface* Puff = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Robosim/M_Puff.M_Puff"));
		To.Material = UMaterialInstanceDynamic::Create(Puff, &Robots);
		To.Part = NewObject<UInstancedStaticMeshComponent>(&Robots);
		To.Part->SetMobility(EComponentMobility::Movable);
		To.Part->SetStaticMesh(Sheet);
		To.Part->SetMaterial(0, To.Material);
		To.Part->SetNumCustomDataFloats(PuffValues);
		To.Part->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		To.Part->SetCastShadow(false);
		To.Part->RegisterComponent();
	}
	const FString Texture = UTF8_TO_TCHAR(E.texture);
	if (Texture != To.Texture)
	{
		To.Texture = Texture;
		UTexture2D* Map = Texture.IsEmpty() ? nullptr : Robots.LoadTexture(Texture, true);
		if (Map) To.Material->SetTextureParameterValue(TEXT("Map"), Map);
		To.Material->SetScalarParameterValue(TEXT("HasMap"), Map ? 1 : 0);
	}
	// The far ones first: they are drawn in this order.
	TArray<TPair<double, int32>> Order;
	Order.Reserve(int32(E.count));
	for (size_t I = 0; I < E.count; ++I)
	{
		const double* P = E.particles[I].p;
		Order.Emplace(-FVector::DistSquared(FVector(P[0], -P[1], P[2]) * 100, Eye), int32(I));
	}
	Order.Sort([](const auto& A, const auto& B) { return A.Key < B.Key; });
	TArray<FTransform> Places;
	TArray<float> Data;
	Places.Reserve(Order.Num());
	Data.Reserve(Order.Num() * PuffValues);
	for (const auto& [Far, I] : Order)
	{
		const rs_particle& P = E.particles[I];
		const float Wide = P.size[0] * 100, High = P.size[1] * 100;
		Places.Emplace(FQuat::Identity, FVector(P.p[0], -P.p[1], P.p[2]) * 100, FVector(Wide, High, FMath::Max(Wide, High)) / 100);
		Data.Append({P.color[0], P.color[1], P.color[2], P.color[3], float(P.seed % 65536) / 65536, P.age, Wide, High});
	}
	const int32 Had = To.Part->GetInstanceCount();
	if (Had > Places.Num())
	{
		TArray<int32> Spare;
		for (int32 I = Had; I-- > Places.Num();) Spare.Add(I);
		To.Part->RemoveInstances(Spare, true);
	}
	else if (Had < Places.Num())
		To.Part->AddInstances(TArray<FTransform>(Places.GetData() + Had, Places.Num() - Had), false, true);
	if (Places.IsEmpty()) return;
	To.Part->BatchUpdateInstancesTransforms(0, Places, true, false, true);
	To.Part->SetCustomData(0, Places.Num() - 1, Data, true);
}

/** One metre, flat. The material turns it to the eye. */
void FRobosimParticles::MakeSheet()
{
	FMeshDescription Description;
	FStaticMeshAttributes Attributes(Description);
	Attributes.Register();
	const FPolygonGroupID Group = Description.CreatePolygonGroup();
	Attributes.GetPolygonGroupMaterialSlotNames()[Group] = TEXT("Puff");
	auto Quad = [&](const FVector3f& Middle, float Half, bool bShown)
	{
		FVertexInstanceID Corners[4];
		for (int32 C = 0; C < 4; ++C)
		{
			const float U = C & 1, V = C >> 1;
			const FVertexID Vertex = Description.CreateVertex();
			Attributes.GetVertexPositions()[Vertex] = Middle + FVector3f(U * 2 - 1, V * 2 - 1, 0) * Half;
			Corners[C] = Description.CreateVertexInstance(Vertex);
			Attributes.GetVertexInstanceNormals()[Corners[C]] = FVector3f::ZAxisVector;
			Attributes.GetVertexInstanceTangents()[Corners[C]] = FVector3f::XAxisVector;
			Attributes.GetVertexInstanceBinormalSigns()[Corners[C]] = 1;
			Attributes.GetVertexInstanceUVs().Set(Corners[C], 0, bShown ? FVector2f(U, V) : FVector2f(0.5f, 0.5f));
		}
		Description.CreateTriangle(Group, {Corners[0], Corners[1], Corners[3]});
		Description.CreateTriangle(Group, {Corners[0], Corners[3], Corners[2]});
	};
	Quad(FVector3f::ZeroVector, 50, true);
	// Specks that make the bounds large enough for every direction.
	Quad(FVector3f(71, 71, 71), 0.01f, false);
	Quad(FVector3f(-71, -71, -71), 0.01f, false);
	Sheet = NewObject<UStaticMesh>(&Robots);
	Sheet->GetStaticMaterials().Add(FStaticMaterial(nullptr, TEXT("Puff")));
	Sheet->GetStaticMaterials().Last().UVChannelData = FMeshUVChannelInfo(1.f);
	UStaticMesh::FBuildMeshDescriptionsParams Params;
	Params.bBuildSimpleCollision = false;
	Params.bFastBuild = true;
	Params.bCommitMeshDescription = false;
#if WITH_EDITOR
	Params.bMarkPackageDirty = false;
#endif
	Sheet->BuildFromMeshDescriptions({&Description}, Params);
}
