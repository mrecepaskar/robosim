#include "RobosimGameMode.h"

#include "Camera/CameraComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Components/VolumetricCloudComponent.h"
#include "Engine/DirectionalLight.h"
#include "Engine/Engine.h"
#include "Engine/PostProcessVolume.h"
#include "Engine/SkyLight.h"
#include "Engine/World.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "RobosimCapture.h"
#include "RobosimEditor.h"
#include "RobosimWorld.h"
#include "UnrealClient.h"

namespace { constexpr int64 VideoRate = 60; }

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
	SunLight->SetForwardShadingPriority(1); // before the moon

	// Shines only while the sun is down. Brighter than the real one, so that a night is not black.
	ADirectionalLight* Moon = W->SpawnActor<ADirectionalLight>(FVector::ZeroVector, FRotator(-50, -60, 0));
	Moon->SetMobility(EComponentMobility::Movable);
	UDirectionalLightComponent* MoonLight = Cast<UDirectionalLightComponent>(Moon->GetLightComponent());
	MoonLight->SetIntensity(1.5f);
	MoonLight->SetLightColor(FLinearColor(0.6f, 0.75f, 1.f));
	MoonLight->SetAtmosphereSunLight(true);
	MoonLight->SetAtmosphereSunLightIndex(1);
	MoonLight->SetVisibility(false);

	W->SpawnActor<ASkyAtmosphere>();
	W->SpawnActor<AVolumetricCloud>();
	ASkyLight* Sky = W->SpawnActor<ASkyLight>();
	Sky->GetLightComponent()->SetMobility(EComponentMobility::Movable);
	Sky->GetLightComponent()->SetRealTimeCaptureEnabled(true);
	APostProcessVolume* Look = W->SpawnActor<APostProcessVolume>();
	Look->bUnbound = true;
	Look->Settings.bOverride_AutoExposureMinBrightness = true;
	Look->Settings.AutoExposureMinBrightness = 2.f; // EV100, a hall or a street with few lamps
	Look->Settings.bOverride_AutoExposureSpeedDown = true;
	Look->Settings.AutoExposureSpeedDown = 3.f; // f-stops a second
	Look->Settings.bOverride_AutoExposureMaxBrightness = true;
	Look->Settings.AutoExposureMaxBrightness = 16.f;
	Look->Settings.bOverride_AutoExposureBias = true;
	Look->Settings.AutoExposureBias = -0.3f; // keeps white parts from burning out in the sun
	Look->Settings.bOverride_LocalExposureShadowContrastScale = true;
	Look->Settings.LocalExposureShadowContrastScale = 0.6f; // the eye sees into shadows, too
	Look->Settings.bOverride_LocalExposureHighlightContrastScale = true;
	Look->Settings.LocalExposureHighlightContrastScale = 0.8f;
	Look->Settings.bOverride_MotionBlurAmount = true;
	Look->Settings.MotionBlurAmount = 0.25f;

	Robots = W->SpawnActor<ARobosimWorld>();
	Robots->Sun = SunLight;
	Robots->Moon = MoonLight;
	Super::StartPlay();

	const TCHAR* Line = FCommandLine::Get();
	FString Value;
	const bool bFilming = FParse::Value(Line, TEXT("RobosimFollow="), Value) || FParse::Value(Line, TEXT("RobosimVideo="), Value) ||
		FParse::Value(Line, TEXT("RobosimShots="), Value);
	if (!bFilming || FParse::Param(Line, TEXT("RobosimEditor"))) Editor = FRobosimEditor::Create(*Robots);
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
	bChase = FParse::Param(FCommandLine::Get(), TEXT("RobosimChase"));
	FParse::Value(FCommandLine::Get(), TEXT("RobosimShots="), ShotFolder);
	FParse::Value(FCommandLine::Get(), TEXT("RobosimShotEvery="), ShotEvery);
	FString Text;
	if (FParse::Value(FCommandLine::Get(), TEXT("RobosimCamera="), Text, false)) Offset.InitFromString(Text);
	if (FParse::Value(FCommandLine::Get(), TEXT("RobosimTarget="), Text, false)) Target.InitFromString(Text);
	FString File;
	if (FParse::Value(FCommandLine::Get(), TEXT("RobosimVideo="), File))
	{
		Video = MakeShared<FRobosimVideo, ESPMode::ThreadSafe>(File, 1920, 1080, VideoRate);
		Recorder = NewObject<URobosimCapture>(this);
		Recorder->SetupImage(1920, 1080, FMath::DegreesToRadians(double(Camera->FieldOfView)), 0.05, 1e6, false,
			[Out = Video](int64 Time, TArray<uint8>&& Rgb) { Out->Write(Time, Rgb); });
		Recorder->SetupAttachment(RootComponent);
		Recorder->SetUsingAbsoluteRotation(true);
		Recorder->RegisterComponent();
	}
	SetActorLocation(Offset);
	if (Controller) Controller->SetControlRotation((Target - Offset).Rotation());
}

void ARobosimPawn::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	const ARobosimGameMode* Mode = GetWorld()->GetAuthGameMode<ARobosimGameMode>();
	if (Mode && Mode->Editor) Mode->Editor->Tick(DeltaSeconds);
	const ARobosimWorld* Robots = Mode ? Mode->Robots : nullptr;
	if (!Robots) return;

	FTransform Model;
	if (!Follow.IsEmpty() && Robots->FindModel(Follow, Model))
	{
		// Trails the model a little, so that its own motion stays visible.
		Target = bHasTarget ? FMath::VInterpTo(Target, Model.GetLocation(), DeltaSeconds, 5.f) : Model.GetLocation();
		bHasTarget = true;
		FVector Eye = Target + Offset;
		if (bChase)
		{
			// Stays behind the model, and turns with it softly.
			Turn = FMath::QInterpTo(Turn, FRotator(0, Model.Rotator().Yaw, 0).Quaternion(), DeltaSeconds, 1.6f);
			Eye = Target + Turn.RotateVector(Offset);
		}
		Eye.Z = FMath::Max(Eye.Z, FMath::Min(15.0, Target.Z));
		SetActorLocation(Eye);
		if (Controller) Controller->SetControlRotation((Target - Eye).Rotation());
	}

	if (Recorder && Robots->SimSeconds() > 0)
	{
		Recorder->Collect();
		const int64 Frame = Robots->SimNanoseconds() * VideoRate / 1'000'000'000;
		if (Frame != LastVideoFrame)
		{
			RecorderWaking = RecorderWaking < 0 ? URobosimCapture::kWaking : FMath::Max(RecorderWaking - 1, 0);
			if (RecorderWaking == 0) LastVideoFrame = Frame;
			Recorder->SetWorldLocationAndRotation(GetActorLocation(), GetControlRotation());
			Recorder->Shoot(Robots->SimNanoseconds(), RecorderWaking);
		}
	}

	const double Now = GetWorld()->GetTimeSeconds();
	// A console command ten seconds after the start, such as ProfileGPU.
	FString Command;
	if (Now > 10 && !bCommanded && Robots->SimSeconds() > 0 && FParse::Value(FCommandLine::Get(), TEXT("RobosimCommand="), Command, false))
		GEngine->Exec(GetWorld(), *Command);
	bCommanded |= Now > 10;
	if (!ShotFolder.IsEmpty() && Robots->SimSeconds() > 0 && Now >= NextShot)
	{
		NextShot = Now + ShotEvery;
		FScreenshotRequest::RequestScreenshot(ShotFolder / FString::Printf(TEXT("%05d.png"), Shots++), true, false);
	}
}

void ARobosimPawn::EndPlay(const EEndPlayReason::Type Reason)
{
	if (Recorder)
	{
		Recorder->Finish();
		Video->Close();
		ROBOSIM_LOG(Display, TEXT("Video skipped %d images"), Recorder->NumSkipped());
	}
	Super::EndPlay(Reason);
}

void ARobosimHud::DrawHUD()
{
	Super::DrawHUD();
	const ARobosimGameMode* Mode = GetWorld()->GetAuthGameMode<ARobosimGameMode>();
	if (Mode && Mode->Editor) return; // it has a status line of its own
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
