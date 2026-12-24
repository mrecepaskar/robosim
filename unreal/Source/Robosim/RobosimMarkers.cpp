#include "RobosimMarkers.h"

#include "Components/LineBatchComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Components/TextRenderComponent.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "MeshDescription.h"
#include "RobosimWorld.h"
#include "StaticMeshAttributes.h"

FRobosimMarkers::FRobosimMarkers(ARobosimWorld& InRobots, const FRobosimApi& InApi) : Robots(InRobots), Api(InApi) {}

FRobosimMarkers::~FRobosimMarkers()
{
	for (auto& [Id, Mark] : Marks)
		if (IsValid(Mark.Part)) Mark.Part->DestroyComponent();
}

void FRobosimMarkers::AddReferencedObjects(FReferenceCollector& Collector)
{
	for (auto& [Id, Mark] : Marks)
	{
		Collector.AddReferencedObject(Mark.Part);
		Collector.AddReferencedObject(Mark.Material);
	}
	for (auto& [Shape, Mesh] : Solids) Collector.AddReferencedObject(Mesh);
}

void FRobosimMarkers::Tick(const rs_world* World, const FVector& Eye)
{
	TSet<uint64> Changed;
	if (const rs_marker_set* Set = Api.rs_markers(World, Seen))
	{
		Seen = Set->version;
		TSet<uint64> Shapes;
		for (size_t I = 0; I < Set->count; ++I)
		{
			const rs_marker& M = Set->markers[I];
			Changed.Add(M.id);
			if (M.kind == RS_MARKER_SOLID) Shapes.Add(M.shape);
			Take(M, Marks.FindOrAdd(M.id));
		}
		for (auto It = Marks.CreateIterator(); It; ++It)
		{
			if (Changed.Contains(It.Key())) continue;
			if (IsValid(It.Value().Part)) It.Value().Part->DestroyComponent();
			It.RemoveCurrent();
		}
		if (Solids.Num() > Shapes.Num() + 50)
			for (auto It = Solids.CreateIterator(); It; ++It)
				if (!Shapes.Contains(It.Key())) It.RemoveCurrent();
		Api.rs_markers_free(Set);
	}
	for (auto& [Id, Mark] : Marks) Place(Mark, Eye, Changed.Contains(Id));
}

void FRobosimMarkers::Take(const rs_marker& M, FMark& To)
{
	const FLinearColor Color(M.color[0], M.color[1], M.color[2], M.color[3]);
	const bool bClear = Color.A < 0.99f;
	const bool bOther = To.Kind != M.kind || (M.kind == RS_MARKER_SOLID && bClear != (To.Color.A < 0.99f));
	if (bOther && IsValid(To.Part)) To.Part->DestroyComponent();
	if (bOther) To.Part = nullptr, To.Material = nullptr;
	const bool bShape = bOther || To.Shape != M.shape;
	To.Kind = M.kind, To.Shape = M.shape, To.Parent = M.parent;
	To.Pose = RobosimFrames::Pose(M.pose);
	To.Scale = FVector(M.scale[0], M.scale[1], M.scale[2]);
	To.Size = M.size, To.Color = Color;

	if (!To.Part)
	{
		UClass* Class = M.kind == RS_MARKER_SOLID ? UStaticMeshComponent::StaticClass() : M.kind == RS_MARKER_TEXT ? UTextRenderComponent::StaticClass() : ULineBatchComponent::StaticClass();
		To.Part = NewObject<UPrimitiveComponent>(&Robots, Class);
		To.Part->SetMobility(EComponentMobility::Movable);
		To.Part->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		To.Part->SetCastShadow(false);
	}
	To.Part->SetHiddenInSceneCapture(!M.for_all); // in general, the robot's cameras must not see them
	if (UStaticMeshComponent* Body = Cast<UStaticMeshComponent>(To.Part))
	{
		if (bShape) Body->SetStaticMesh(Solid(M));
		if (!To.Material)
		{
			To.Material = UMaterialInstanceDynamic::Create(LoadObject<UMaterialInterface>(nullptr,
				bClear ? TEXT("/Game/Robosim/M_MarkerClear.M_MarkerClear") : TEXT("/Game/Robosim/M_Marker.M_Marker")), &Robots);
			Body->SetMaterial(0, To.Material);
		}
		To.Material->SetVectorParameterValue(TEXT("BaseColor"), Color);
	}
	else if (UTextRenderComponent* Words = Cast<UTextRenderComponent>(To.Part))
	{
		Words->SetText(FText::FromString(UTF8_TO_TCHAR(M.text)));
		Words->SetTextRenderColor(Color.ToFColorSRGB());
		Words->SetHorizontalAlignment(EHTA_Center);
		Words->SetVerticalAlignment(EVRTA_TextCenter);
		Words->SetWorldSize(FMath::Clamp(To.Size, 0.01, 1000.0) * 100);
	}
	else
	{
		To.Points.SetNumUninitialized(M.point_count);
		To.Colors.SetNumUninitialized(M.colors ? M.point_count : 0);
		for (size_t I = 0; I < M.point_count; ++I)
		{
			const float* P = M.points + 3 * I;
			To.Points[I] = FVector(P[0], -P[1], P[2]) * To.Scale * 100;
			if (M.colors) To.Colors[I] = FLinearColor(M.colors[4 * I], M.colors[4 * I + 1], M.colors[4 * I + 2], M.colors[4 * I + 3]);
		}
	}
	if (!To.Part->IsRegistered()) To.Part->RegisterComponent();
}

void FRobosimMarkers::Place(FMark& Mark, const FVector& Eye, bool bNew)
{
	const FTransform* Parent = Mark.Parent ? Robots.PoseOfId(Mark.Parent) : nullptr;
	const FTransform Now = Parent ? Mark.Pose * *Parent : Mark.Pose;
	if (Mark.Kind == RS_MARKER_TEXT)
	{
		// Letters look at whoever reads them.
		Mark.Part->SetWorldLocationAndRotation(Now.GetLocation(), (Eye - Now.GetLocation()).Rotation());
		return;
	}
	if (!bNew && Now.Equals(Mark.Drawn, 1e-3)) return;
	Mark.Drawn = Now;
	ULineBatchComponent* Batch = Cast<ULineBatchComponent>(Mark.Part);
	if (!Batch)
	{
		Mark.Part->SetWorldTransform(FTransform(Now.GetRotation(), Now.GetLocation(), Mark.Scale));
		return;
	}
	auto Color = [&](int32 I) { return Mark.Colors.IsValidIndex(I) ? Mark.Colors[I] : Mark.Color; };
	Batch->BatchedLines.Reset();
	Batch->BatchedPoints.Reset();
	if (Mark.Kind == RS_MARKER_LINES)
		for (int32 I = 0; I + 1 < Mark.Points.Num(); I += 2)
			Batch->BatchedLines.Emplace(Now.TransformPosition(Mark.Points[I]), Now.TransformPosition(Mark.Points[I + 1]), Color(I), 0.f, 2.f, SDPG_World);
	else
		for (int32 I = 0; I < Mark.Points.Num(); ++I)
			Batch->BatchedPoints.Emplace(Now.TransformPosition(Mark.Points[I]), Color(I), 6.f, 0.f, SDPG_World);
	Batch->MarkRenderStateDirty();
}

UStaticMesh* FRobosimMarkers::Solid(const rs_marker& M)
{
	if (const TObjectPtr<UStaticMesh>* Known = Solids.Find(M.shape)) return *Known;
	FMeshDescription Description;
	FStaticMeshAttributes Attributes(Description);
	Attributes.Register();
	const FPolygonGroupID Group = Description.CreatePolygonGroup();
	Attributes.GetPolygonGroupMaterialSlotNames()[Group] = TEXT("Marker");
	auto Point = [&](size_t I) { const float* P = M.points + 3 * I; return FVector3f(P[0], -P[1], P[2]) * 100.f; };
	// Faces that meet at a point, so that round shapes look round and edges stay edges.
	auto Key = [](const FVector3f& P) { return FIntVector(FMath::RoundToInt(P.X * 100), FMath::RoundToInt(P.Y * 100), FMath::RoundToInt(P.Z * 100)); };
	TMultiMap<FIntVector, FVector3f> Faces;
	for (size_t I = 0; I + 2 < M.point_count; I += 3)
	{
		const FVector3f A = Point(I), B = Point(I + 1), C = Point(I + 2);
		const FVector3f Normal = FVector3f::CrossProduct(C - A, B - A).GetSafeNormal();
		if (!Normal.IsZero())
			for (const FVector3f& P : {A, B, C}) Faces.AddUnique(Key(P), Normal);
	}
	auto Smooth = [&](const FVector3f& P, const FVector3f& Normal)
	{
		FVector3f Sum = FVector3f::ZeroVector;
		const FIntVector At = Key(P);
		for (auto It = Faces.CreateConstKeyIterator(At); It; ++It)
			if (FVector3f::DotProduct(It.Value(), Normal) > 0.8f) Sum += It.Value();
		return Sum.GetSafeNormal(UE_SMALL_NUMBER, Normal);
	};
	for (size_t I = 0; I + 2 < M.point_count; I += 3)
	{
		const FVector3f A = Point(I), B = Point(I + 1), C = Point(I + 2);
		// Mirroring y turned the triangles around.
		const FVector3f Normal = FVector3f::CrossProduct(C - A, B - A).GetSafeNormal();
		if (Normal.IsZero()) continue;
		FVertexInstanceID Corners[3];
		for (int32 K = 0; K < 3; ++K)
		{
			const FVertexID Vertex = Description.CreateVertex();
			Attributes.GetVertexPositions()[Vertex] = K == 0 ? A : K == 1 ? B : C;
			Corners[K] = Description.CreateVertexInstance(Vertex);
			const FVector3f Shown = Smooth(Point(I + K), Normal);
			FVector3f Side, Other;
			Shown.FindBestAxisVectors(Side, Other);
			Attributes.GetVertexInstanceNormals()[Corners[K]] = Shown;
			Attributes.GetVertexInstanceTangents()[Corners[K]] = Side;
			Attributes.GetVertexInstanceBinormalSigns()[Corners[K]] = 1;
			const float* Color = M.colors ? M.colors + 4 * (I + K) : nullptr;
			Attributes.GetVertexInstanceColors()[Corners[K]] = Color ? FVector4f(Color[0], Color[1], Color[2], Color[3]) : FVector4f(1, 1, 1, 1);
		}
		Description.CreateTriangle(Group, {Corners[0], Corners[1], Corners[2]});
	}
	UStaticMesh* Mesh = nullptr;
	if (Description.Triangles().Num() > 0)
	{
		Mesh = NewObject<UStaticMesh>(&Robots);
		Mesh->GetStaticMaterials().Add(FStaticMaterial(nullptr, TEXT("Marker")));
		Mesh->GetStaticMaterials().Last().UVChannelData = FMeshUVChannelInfo(1.f);
		UStaticMesh::FBuildMeshDescriptionsParams Params;
		Params.bBuildSimpleCollision = false;
		Params.bFastBuild = true;
		Params.bCommitMeshDescription = false;
#if WITH_EDITOR
		Params.bMarkPackageDirty = false;
#endif
		Mesh->BuildFromMeshDescriptions({&Description}, Params);
	}
	Solids.Add(M.shape, Mesh);
	return Mesh;
}
