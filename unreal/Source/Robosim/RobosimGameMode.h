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

/**
 * Free camera; with -RobosimFollow=MODEL it follows a model instead, with -RobosimPath=FILE it goes along a path (docs/video.md).
 * -RobosimVideo=FILE.mp4 records it, and into FILE.wav what is heard there.
 */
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
	int64 LastVideoFrame = -1, VideoFrames = 0;
	bool bTakesOnly = false;
	double TakesPace = -1;
	/** With -RobosimTakes: over the time between two takes, and out after the last one. */
	void GoToNextTake(class ARobosimWorld& Robots);
	FString Follow, ShotFolder;
	FVector Offset = FVector(-220, 160, 70); // cm, from the followed model
	FVector Target = FVector::ZeroVector;
	bool bHasTarget = false;
	bool bChase = false;
	FQuat Turn = FQuat::Identity;

	/** Where the camera is and looks at a time of the simulation. Points without a time in between belong to one take, a new take is a cut. */
	struct FKey { double Time; FVector Eye, At; double Fov; FString Model; double Stop, Season; };
	void ReadPath();
	/** True when a take holds at this time. */
	bool AlongPath(class ARobosimWorld& Robots);
	/** What an ear at the camera hears until this frame, into the file beside the video. */
	void Hear(const class ARobosimWorld& Robots, int64 Frame);
	TArray<TArray<FKey>> Takes;
	/** Where the eye goes in a take, for ARobosimWorld::HoldTrees; nothing when only the simulation knows it. */
	static TArray<FVector4> WayOf(const TArray<FKey>& Keys);
	TArray<FVector4> Way;
	bool bWayKnown = false; // it is that of this take
	FString PathFile;
	FDateTime PathRead;
	FVector PathGoal = FVector::ZeroVector, Lag = FVector::ZeroVector; // where the model was at PathTime, and how far behind it the camera was
	double PathTime = 0;
	double NextLook = 0;
	int32 Take = -1;
	TUniquePtr<FArchive> Ear;
	int64 FirstFrame = -1, Heard = 0;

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
