#pragma once

#include "CoreMinimal.h"
#include "GameFramework/DefaultPawn.h"
#include "GameFramework/GameModeBase.h"
#include "GameFramework/HUD.h"
#include "RobosimGameMode.generated.h"

class ARobosimWorld;
class UCameraComponent;
class URobosimCapture;
class FRobosimVideo;

/** Puts the simulated world, the sky and the sun into an empty level. */
UCLASS()
class ARobosimGameMode : public AGameModeBase
{
	GENERATED_BODY()

public:
	ARobosimGameMode();
	virtual void StartPlay() override;

	UPROPERTY() TObjectPtr<ARobosimWorld> Robots;
	/** The world editor over the picture. Off while the camera follows a model, or records. */
	TSharedPtr<class FRobosimEditor> Editor;
};

/** Free camera; with -RobosimFollow=MODEL it follows a model instead. -RobosimVideo=FILE.mp4 records it. */
UCLASS()
class ARobosimPawn : public ADefaultPawn
{
	GENERATED_BODY()

public:
	ARobosimPawn();
	virtual void BeginPlay() override;
	virtual void Tick(float DeltaSeconds) override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;

private:
	UPROPERTY() TObjectPtr<UCameraComponent> Camera;
	UPROPERTY() TObjectPtr<URobosimCapture> Recorder;
	int32 RecorderWaking = -1; // images that are still to be drawn for nobody; -1: not begun
	TSharedPtr<FRobosimVideo, ESPMode::ThreadSafe> Video;
	int64 LastVideoFrame = -1;
	FString Follow, ShotFolder;
	FVector Offset = FVector(-220, 160, 70); // cm, from the followed model
	FVector Target = FVector::ZeroVector;
	bool bHasTarget = false;
	bool bChase = false;
	FQuat Turn = FQuat::Identity;
	double ShotEvery = 1, NextShot = 0;
	bool bCommanded = false;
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
