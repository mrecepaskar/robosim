#pragma once

#include "CoreMinimal.h"
#include "RobosimCore.h"
#include "UObject/StrongObjectPtr.h"

class AActor;
class UMaterialInterface;
class UStaticMeshComponent;

/** What turns so fast that no eye and no camera sees it is drawn as the haze that it leaves: the disc of a propeller. */
class FRobosimSpin
{
public:
	FRobosimSpin(AActor& InOwner, const FRobosimApi& InApi);

	/** A visual that moves. Whether it is a propeller is seen when it turns. */
	void Add(uint64 Id, const rs_visual& Visual, UStaticMeshComponent* Part);
	void Forget(uint64 Id);
	/** After its part was put to its place. Time in nanoseconds. */
	void Turn(uint64 Id, int64 Time);

private:
	struct FPart
	{
		FString Mesh, Submesh;
		int32 bCentered = 0;
		TWeakObjectPtr<UStaticMeshComponent> Blades, Haze;
		FQuat Last = FQuat::Identity;
		int64 When = 0;
		int32 Fast = 0;       // pictures until its blades are seen again
		bool bNone = false;   // no propeller: a wheel, a hub
		FTransform In;        // of the haze, in the frame of the visual
	};
	/** Makes the haze of a part that turns around this axis of its own. */
	bool Make(FPart& Part, const FVector& Axis);

	AActor& Owner;
	const FRobosimApi& Api;
	TStrongObjectPtr<UMaterialInterface> Material;
	TMap<uint64, FPart> Parts;
};
