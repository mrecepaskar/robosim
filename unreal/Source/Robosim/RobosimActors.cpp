// Walking people. The core gives a mesh for every moment of their motion; this file keeps
// the last few hundred of them ready and shows the right one.
#include "RobosimWorld.h"

#include "Async/Async.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "MeshDescription.h"
#include "StaticMeshAttributes.h"

namespace
{
	constexpr int32 MostFrames = 400; // about 1 MB each
	constexpr uint32 Ahead = 4;       // frames that are made before they are due

	TSharedPtr<FMeshDescription> Describe(const FRobosimApi& Api, const FString& Name)
	{
		char Err[512] = "";
		const rs_mesh* Source = Api.rs_mesh_load(TCHAR_TO_UTF8(*Name), "", 0, Err, sizeof Err);
		if (!Source)
		{
			UE_LOG(LogRobosim, Warning, TEXT("Cannot make %s: %s"), *Name, UTF8_TO_TCHAR(Err));
			return nullptr;
		}
		TSharedPtr<FMeshDescription> Out = MakeShared<FMeshDescription>();
		FStaticMeshAttributes Attributes(*Out);
		Attributes.Register();
		TVertexAttributesRef<FVector3f> Positions = Attributes.GetVertexPositions();
		TVertexInstanceAttributesRef<FVector3f> Normals = Attributes.GetVertexInstanceNormals(), Tangents = Attributes.GetVertexInstanceTangents();
		TVertexInstanceAttributesRef<float> Signs = Attributes.GetVertexInstanceBinormalSigns();
		TVertexInstanceAttributesRef<FVector2f> Uvs = Attributes.GetVertexInstanceUVs();
		for (size_t S = 0; S < Source->submesh_count; ++S)
		{
			const rs_submesh& Sub = Source->submeshes[S];
			const FPolygonGroupID Group = Out->CreatePolygonGroup();
			Attributes.GetPolygonGroupMaterialSlotNames()[Group] = *FString::Printf(TEXT("Slot%d"), int32(S));
			TArray<FVertexInstanceID> Corners;
			Corners.Reserve(Sub.vertex_count);
			for (size_t I = 0; I < Sub.vertex_count; ++I)
			{
				const float *P = Sub.positions + 3 * I, *N = Sub.normals + 3 * I;
				const FVertexID Vertex = Out->CreateVertex();
				Positions[Vertex] = FVector3f(P[0], -P[1], P[2]) * 100.f;
				const FVertexInstanceID Corner = Out->CreateVertexInstance(Vertex);
				const FVector3f Normal(N[0], -N[1], N[2]);
				FVector3f Side, Other;
				Normal.FindBestAxisVectors(Side, Other);
				Normals[Corner] = Normal, Tangents[Corner] = Side, Signs[Corner] = 1;
				if (Sub.uvs) Uvs.Set(Corner, 0, FVector2f(Sub.uvs[2 * I], Sub.uvs[2 * I + 1]));
				Corners.Add(Corner);
			}
			for (size_t I = 0; I + 2 < Sub.index_count; I += 3)
			{
				const uint32 A = Sub.indices[I], B = Sub.indices[I + 1], C = Sub.indices[I + 2];
				if (A != B && B != C && A != C) Out->CreateTriangle(Group, {Corners[A], Corners[B], Corners[C]});
			}
		}
		Api.rs_mesh_free(Source);
		return Out;
	}
}

/** The mesh of a frame when it is ready; null while it is being made. The first one is made at once. */
UStaticMesh* ARobosimWorld::ActorFrame(const FString& Mesh, uint32 Index)
{
	const FString Name = FString::Printf(TEXT("%s:%u"), *Mesh, Index);
	if (Index == 0)
	{
		rs_visual V{};
		FCStringAnsi::Strncpy(V.mesh, TCHAR_TO_UTF8(*Name), sizeof V.mesh);
		return LoadMesh(V); // with the materials that the others share
	}
	FFrame& Frame = ActorFrames.FindOrAdd(Name);
	Frame.Used = GFrameCounter;
	if (const TObjectPtr<UStaticMesh>* Ready = ActorMeshes.Find(Name)) return *Ready;
	if (!Frame.Making.IsValid()) Frame.Making = Async(EAsyncExecution::ThreadPool, [this, Name] { return Describe(Api, Name); });
	if (!Frame.Making.IsReady()) return nullptr;
	const TSharedPtr<FMeshDescription> Description = Frame.Making.Consume();
	UStaticMesh* First = ActorFrame(Mesh, 0);
	UStaticMesh* Out = nullptr;
	if (Description && First)
	{
		Out = NewObject<UStaticMesh>(this);
		Out->SetStaticMaterials(First->GetStaticMaterials());
		UStaticMesh::FBuildMeshDescriptionsParams Params;
		Params.bBuildSimpleCollision = false;
		Params.bFastBuild = true;
		Params.bCommitMeshDescription = false;
#if WITH_EDITOR
		Params.bMarkPackageDirty = false;
#endif
		Out->BuildFromMeshDescriptions({Description.Get()}, Params);
	}
	ActorMeshes.Add(Name, Out);
	return Out;
}

void ARobosimWorld::MoveActors()
{
	for (auto& [Id, Walker] : Walkers)
	{
		// The next ones are asked for early, so that they are there when their time comes.
		for (uint32 K = 1; K <= Ahead; ++K)
			if (Walker.Wanted + K < Walker.Frames) ActorFrame(Walker.Mesh, Walker.Wanted + K);
		if (Walker.Wanted == Walker.Shown) continue;
		UStaticMesh* Mesh = ActorFrame(Walker.Mesh, Walker.Wanted);
		const TObjectPtr<USceneComponent>* Part = Parts.Find(Id);
		if (UStaticMeshComponent* Body = Mesh && Part ? Cast<UStaticMeshComponent>(Part->Get()) : nullptr)
		{
			Body->SetStaticMesh(Mesh);
			Walker.Shown = Walker.Wanted;
		}
	}
	while (ActorFrames.Num() > MostFrames)
	{
		const FString* Oldest = nullptr;
		uint64 Since = GFrameCounter;
		for (const auto& [Name, Frame] : ActorFrames)
			if (Frame.Used < Since && !Frame.Making.IsValid()) Oldest = &Name, Since = Frame.Used;
		if (!Oldest || GFrameCounter - Since < 10) break;
		const FString Name = *Oldest;
		ActorMeshes.Remove(Name);
		ActorFrames.Remove(Name);
	}
}
