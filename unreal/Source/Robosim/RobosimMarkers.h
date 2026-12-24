#pragma once

#include "CoreMinimal.h"
#include "RobosimCore.h"
#include "UObject/GCObject.h"

class ARobosimWorld;
class UMaterialInstanceDynamic;
class UPrimitiveComponent;
class UStaticMesh;

/** Draws what programs put into the scene with the service /marker: shapes, lines, points and text. */
class FRobosimMarkers : public FGCObject
{
public:
	FRobosimMarkers(ARobosimWorld& Robots, const FRobosimApi& Api);
	virtual ~FRobosimMarkers() override;

	void Tick(const rs_world* World, const FVector& Eye);
	int32 Num() const { return Marks.Num(); }

	virtual void AddReferencedObjects(FReferenceCollector& Collector) override;
	virtual FString GetReferencerName() const override { return TEXT("FRobosimMarkers"); }

private:
	struct FMark
	{
		TObjectPtr<UPrimitiveComponent> Part;
		TObjectPtr<UMaterialInstanceDynamic> Material;
		int32 Kind = 0;
		uint64 Shape = 0;
		rs_id Parent = 0;
		FTransform Pose, Drawn; // on the parent; in the world
		FVector Scale = FVector::OneVector;
		double Size = 0;
		FLinearColor Color;
		TArray<FVector> Points;      // of lines and points, scaled
		TArray<FLinearColor> Colors;
	};
	void Take(const rs_marker& From, FMark& To);
	void Place(FMark& Mark, const FVector& Eye, bool bNew);
	UStaticMesh* Solid(const rs_marker& From);

	ARobosimWorld& Robots;
	const FRobosimApi& Api;
	uint64 Seen = 0;
	TMap<uint64, FMark> Marks;
	TMap<uint64, TObjectPtr<UStaticMesh>> Solids; // by shape
};
