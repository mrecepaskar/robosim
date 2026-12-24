#pragma once

#include "CoreMinimal.h"
#include "RobosimCore.h"
#include "UObject/GCObject.h"

class ARobosimWorld;
class UInstancedStaticMeshComponent;
class UMaterialInstanceDynamic;
class UStaticMesh;

/** Draws the smoke and dust of <particle_emitter>: soft puffs that face the eye. Their places come from the core. */
class FRobosimParticles : public FGCObject
{
public:
	FRobosimParticles(ARobosimWorld& Robots, const FRobosimApi& Api);
	virtual ~FRobosimParticles() override;

	void Tick(const rs_world* World, const FVector& Eye);
	int32 Num() const { return Count; }

	virtual void AddReferencedObjects(FReferenceCollector& Collector) override;
	virtual FString GetReferencerName() const override { return TEXT("FRobosimParticles"); }

private:
	struct FCloud
	{
		TObjectPtr<UInstancedStaticMeshComponent> Part;
		TObjectPtr<UMaterialInstanceDynamic> Material;
		FString Texture;
	};
	void Show(const rs_emitter& From, FCloud& To, const FVector& Eye);
	void MakeSheet();

	ARobosimWorld& Robots;
	const FRobosimApi& Api;
	uint64 Seen = 0;
	int32 Count = 0;
	TMap<rs_id, FCloud> Clouds;
	TObjectPtr<UStaticMesh> Sheet;
};
