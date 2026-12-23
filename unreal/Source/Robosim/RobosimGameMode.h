#pragma once

#include "CoreMinimal.h"
#include "GameFramework/DefaultPawn.h"
#include "GameFramework/GameModeBase.h"
#include "GameFramework/HUD.h"
#include "RobosimGameMode.generated.h"

class ARobosimWorld;
class UCameraComponent;

/** Puts the simulated world, the sky and the sun into an empty level. */
UCLASS()
class ARobosimGameMode : public AGameModeBase
{
	GENERATED_BODY()

public:
	ARobosimGameMode();
	virtual void StartPlay() override;

	UPROPERTY() TObjectPtr<ARobosimWorld> Robots;
};

/** Free camera; with -RobosimFollow=MODEL it follows a model instead. */
UCLASS()
class ARobosimPawn : public ADefaultPawn
{
	GENERATED_BODY()

public:
	ARobosimPawn();
	virtual void BeginPlay() override;
	virtual void Tick(float DeltaSeconds) override;

private:
	UPROPERTY() TObjectPtr<UCameraComponent> Camera;
	FString Follow, ShotFolder;
	FVector Offset = FVector(-220, 160, 70); // cm, from the followed model
	FVector Target = FVector::ZeroVector;
	bool bHasTarget = false;
	double ShotEvery = 1, NextShot = 0;
	int32 Shots = 0;
};

/** Simulation time and speed in the corner. */
UCLASS()
class ARobosimHud : public AHUD
{
	GENERATED_BODY()

public:
	virtual void DrawHUD() override;

private:
	double FrameMs = 0;
};
