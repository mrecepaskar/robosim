#pragma once

#include "CoreMinimal.h"
#include "RobosimCore.h"
#include "UObject/GCObject.h"

class UDirectionalLightComponent;
class UInstancedStaticMeshComponent;
class UMaterialInstanceDynamic;

/** Draws the flashes of a storm where the core says that they strike; the thunder comes from the core, too. */
class FRobosimLightning : public FGCObject
{
public:
	explicit FRobosimLightning(AActor& InOwner) : Owner(InOwner) {}
	/** Once a frame. `Eye` is where the viewer stands. */
	void Tick(const rs_environment& Now, const FVector& Eye);

	/** How bright the flash makes fog and clouds now, candela for each square metre. */
	double Shine = 0;

	virtual void AddReferencedObjects(FReferenceCollector& Collector) override;
	virtual FString GetReferencerName() const override { return TEXT("FRobosimLightning"); }

private:
	void Strike(int32 Which, const FVector& Foot, const FVector& Eye);

	AActor& Owner;
	int32 Last = 0;
	double CloudBase = 1200; // metres, where it comes from
	TObjectPtr<UInstancedStaticMeshComponent> Bolt;
	TObjectPtr<UMaterialInstanceDynamic> Glow;
	TObjectPtr<UDirectionalLightComponent> Light;
};
