#include "RobosimGameMode.h"

#include "Camera/CameraComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Components/VolumetricCloudComponent.h"
#include "Engine/DirectionalLight.h"
#include "Engine/Engine.h"
#include "Engine/ExponentialHeightFog.h"
#include "Engine/PostProcessVolume.h"
#include "Engine/SkyLight.h"
#include "Engine/World.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "RobosimWorld.h"
#include "UnrealClient.h"

ARobosimGameMode::ARobosimGameMode()
{
	DefaultPawnClass = ARobosimPawn::StaticClass();
	HUDClass = ARobosimHud::StaticClass();
}

void ARobosimGameMode::StartPlay()
{
	UWorld* W = GetWorld();

	ADirectionalLight* Sun = W->SpawnActor<ADirectionalLight>(FVector::ZeroVector, FRotator(-32, 35, 0));
	Sun->SetMobility(EComponentMobility::Movable);
	UDirectionalLightComponent* SunLight = Cast<UDirectionalLightComponent>(Sun->GetLightComponent());
	SunLight->SetIntensity(75000.f); // lux, clear day
	SunLight->SetAtmosphereSunLight(true);
	SunLight->SetLightSourceAngle(0.53f);

	W->SpawnActor<ASkyAtmosphere>();
	W->SpawnActor<AVolumetricCloud>();
	ASkyLight* Sky = W->SpawnActor<ASkyLight>();
	Sky->GetLightComponent()->SetMobility(EComponentMobility::Movable);
	Sky->GetLightComponent()->SetRealTimeCaptureEnabled(true);
	AExponentialHeightFog* Fog = W->SpawnActor<AExponentialHeightFog>();
	Fog->GetComponent()->SetFogDensity(0.004f);

	APostProcessVolume* Look = W->SpawnActor<APostProcessVolume>();
	Look->bUnbound = true;
	Look->Settings.bOverride_AutoExposureMinBrightness = true;
	Look->Settings.AutoExposureMinBrightness = 8.f; // EV100
	Look->Settings.bOverride_AutoExposureMaxBrightness = true;
	Look->Settings.AutoExposureMaxBrightness = 16.f;
	Look->Settings.bOverride_MotionBlurAmount = true;
	Look->Settings.MotionBlurAmount = 0.25f;

	Robots = W->SpawnActor<ARobosimWorld>();
	Super::StartPlay();
}

ARobosimPawn::ARobosimPawn()
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_PostUpdateWork; // after the models have moved
	Camera = CreateDefaultSubobject<UCameraComponent>(TEXT("Camera"));
	Camera->SetupAttachment(RootComponent);
	Camera->bUsePawnControlRotation = true;
	Camera->SetFieldOfView(60.f);
	GetMeshComponent()->SetVisibility(false);
	SetActorEnableCollision(false);
}

void ARobosimPawn::BeginPlay()
{
	Super::BeginPlay();
	FParse::Value(FCommandLine::Get(), TEXT("RobosimFollow="), Follow);
	FParse::Value(FCommandLine::Get(), TEXT("RobosimShots="), ShotFolder);
	FParse::Value(FCommandLine::Get(), TEXT("RobosimShotEvery="), ShotEvery);
	FString Text;
	if (FParse::Value(FCommandLine::Get(), TEXT("RobosimCamera="), Text, false)) Offset.InitFromString(Text);
	SetActorLocation(Offset);
	if (Controller) Controller->SetControlRotation((-Offset).Rotation());
}

void ARobosimPawn::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	const ARobosimGameMode* Mode = GetWorld()->GetAuthGameMode<ARobosimGameMode>();
	const ARobosimWorld* Robots = Mode ? Mode->Robots : nullptr;
	if (!Robots) return;

	FTransform Model;
	if (!Follow.IsEmpty() && Robots->FindModel(Follow, Model))
	{
		// Trails the model a little, so that its own motion stays visible.
		Target = bHasTarget ? FMath::VInterpTo(Target, Model.GetLocation(), DeltaSeconds, 5.f) : Model.GetLocation();
		bHasTarget = true;
		FVector Eye = Target + Offset;
		Eye.Z = FMath::Max(Eye.Z, 15.0);
		SetActorLocation(Eye);
		if (Controller) Controller->SetControlRotation((Target - Eye).Rotation());
	}

	const double Now = GetWorld()->GetTimeSeconds();
	if (!ShotFolder.IsEmpty() && Robots->SimSeconds() > 0 && Now >= NextShot)
	{
		NextShot = Now + ShotEvery;
		FScreenshotRequest::RequestScreenshot(ShotFolder / FString::Printf(TEXT("%05d.png"), Shots++), true, false);
	}
}

void ARobosimHud::DrawHUD()
{
	Super::DrawHUD();
	const ARobosimGameMode* Mode = GetWorld()->GetAuthGameMode<ARobosimGameMode>();
	const FRobosimRunner* Runner = Mode && Mode->Robots ? Mode->Robots->GetRunner() : nullptr;
	FrameMs = FMath::Lerp(FrameMs, GetWorld()->GetDeltaSeconds() * 1000.0, 0.05);
	const FString Line = !Runner ? TEXT("The robosim core is not loaded, see the log")
		: Runner->HasFailed() ? TEXT("The world could not be opened, see the log")
		: !Runner->World() ? TEXT("Opening the world...")
		: FString::Printf(TEXT("sim %.2f s   real time x%.2f   physics %.2f ms/step   %.0f fps"),
			Mode->Robots->SimSeconds(), Runner->RealTimeFactor(), Runner->StepMilliseconds(),
			FrameMs > 0 ? 1000.0 / FrameMs : 0.0);
	DrawText(Line, FLinearColor::White, 24, 20, GEngine->GetMediumFont(), 1.2f);
}
