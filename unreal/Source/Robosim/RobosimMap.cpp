#include "RobosimMap.h"

#include "Framework/Application/SlateApplication.h"
#include "Fonts/FontMeasure.h"
#include "RobosimEditor.h"
#include "RobosimStyle.h"

using namespace RobosimUi;

namespace
{
	constexpr double Margin = 1.25; // the picture is so much larger than the map, for the moment until the next one
	constexpr int32 Settling = 14;  // pictures in a row until brightness and light have come to rest
}

void SRobosimMap::Construct(const FArguments&, TSharedRef<FRobosimEditor> InEditor)
{
	Editor = InEditor;
	SetClipping(EWidgetClipping::ClipToBounds);
}

SRobosimMap::~SRobosimMap()
{
	if (Capture.IsValid() && !IsEngineExitRequested()) Capture->DestroyComponent();
}

FVector2D SRobosimMap::ToMap(const FGeometry& G, const FVector& P) const
{
	return FVector2D(G.GetLocalSize()) / 2 + (FVector2D(P) - Center) / Scale;
}

FVector SRobosimMap::ToWorld(const FGeometry& G, const FVector2D& Local) const
{
	return FVector(Center + (Local - FVector2D(G.GetLocalSize()) / 2) * Scale, 0);
}

bool SRobosimMap::Ground(const FVector& Under, FVector& Out) const
{
	const auto Ed = Editor.Pin();
	ARobosimWorld::FHit Hit;
	Out = Under;
	if (!Ed || !Ed->World() || !Ed->World()->Raycast(FVector(Under.X, Under.Y, Top + 1000), FVector(0, 0, -1), Hit)) return false;
	Out = Hit.Point;
	return true;
}

int32 SRobosimMap::PlanStop(const FGeometry& G, const FVector2D& Local) const
{
	const auto Ed = Editor.Pin();
	return Ed ? Ed->PlanAt([&](const FVector& P, FVector2D& At) { At = ToMap(G, P); return true; }, Local) : INDEX_NONE;
}

FString SRobosimMap::ModelAt(const FVector& Point) const
{
	const auto Ed = Editor.Pin();
	FString Best;
	double Least = 0;
	if (Ed && Ed->World())
		for (const FString& Name : Ed->World()->ModelNames())
		{
			FTransform At;
			const FBox Box = Ed->World()->ModelBox(Name);
			if (!Box.IsValid || !Ed->Pose(Name, At)) continue;
			// Small ones are easier to hit than they are large.
			const FVector Local = At.InverseTransformPosition(FVector(Point.X, Point.Y, At.GetLocation().Z)), Grow(8 * Scale, 8 * Scale, 0);
			const double Size = Box.GetSize().X * Box.GetSize().Y;
			if (Local.X < Box.Min.X - Grow.X || Local.X > Box.Max.X + Grow.X || Local.Y < Box.Min.Y - Grow.Y || Local.Y > Box.Max.Y + Grow.Y) continue;
			if (Size > 2e8 || (!Best.IsEmpty() && Size >= Least)) continue; // not the ground
			Best = Name, Least = Size;
		}
	return Best;
}

void SRobosimMap::Everything()
{
	const auto Ed = Editor.Pin();
	if (!Ed || !Ed->World()) return;
	FBox2D All(ForceInit);
	for (const FString& Name : Ed->World()->ModelNames())
	{
		FTransform At;
		const FBox Box = Ed->World()->ModelBox(Name);
		if (Ed->Pose(Name, At) && Box.IsValid && Box.GetSize().GetMax() < 60000) All += FBox2D(FVector2D(Box.TransformBy(At).Min), FVector2D(Box.TransformBy(At).Max));
	}
	Frame(All);
}

void SRobosimMap::Frame(const FBox2D& Box)
{
	bFollow = false;
	Center = Box.bIsValid ? Box.GetCenter() : FVector2D::ZeroVector;
	Scale = FMath::Clamp((Box.bIsValid ? Box.GetSize().GetMax() : 10000) / FMath::Max(FVector2D(GetTickSpaceGeometry().GetLocalSize()).GetMin() * 0.94, 1.0), 1, 400);
	Settle = Settling;
}

void SRobosimMap::Zoom(double Steps)
{
	Scale = FMath::Clamp(Scale * FMath::Pow(1.25, -Steps), 0.5, 1000.0);
	Settle = Settling;
}

void SRobosimMap::Tick(const FGeometry& G, const double Time, const float)
{
	const auto Ed = Editor.Pin();
	const FVector2D Size(G.GetLocalSize());
	if (!Ed || !Ed->World() || Size.GetMin() < 20) return;
	if (const FString File = Ed->World()->GetWorldFile(); File != World) World = File, ListedAt = 0, Settle = Settling, Center = FVector2D::ZeroVector, bFollow = bNew = true;
	if (Time > ListedAt + 1)
	{
		ListedAt = Time;
		Vehicles.Reset();
		Top = 5000;
		for (const FString& Name : Ed->World()->ModelNames())
		{
			FTransform At;
			if (!Ed->Pose(Name, At)) continue;
			if (const FBox Box = Ed->World()->ModelBox(Name); Box.IsValid) Top = FMath::Max(Top, Box.TransformBy(At).Max.Z);
			const auto Asset = Ed->AssetOf(Name);
			if (Ed->FlightOf(Name) || (Asset && Asset->bFlies)) Vehicles.Add(Name);
		}
		Top = FMath::Min(Top, 200000.0);
		// Many at once: the map begins with all of them and their ways.
		if (bNew && Vehicles.Num() > 1 && Ed->Selected.IsEmpty())
		{
			FBox2D All(ForceInit);
			for (const FString& Name : Vehicles)
				if (FTransform At; Ed->Pose(Name, At)) All += FVector2D(At.GetLocation());
			for (const auto& Trail : Ed->Trails)
				for (const FVector& Point : Trail.Value) All += FVector2D(Point);
			Frame(All.ExpandBy(FMath::Max(1000.0, All.GetSize().GetMax() * 0.05)));
		}
		bNew = false;
	}
	if (FTransform At; bFollow && Ed->Pose(Ed->Selected, At)) Center = FVector2D(At.GetLocation());
	const bool bMoved = FVector2D::Distance(Center, ShotCenter) > Size.GetMin() * Scale * 0.04 || !FMath::IsNearlyEqual(ShotSize.X, Size.X * Scale * Margin, 1);
	if (bMoved) Settle = FMath::Max(Settle, 3);
	if (Settle > 0 || Time > ShotAt + 0.5)
	{
		ShotAt = Time, Settle = FMath::Max(Settle - 1, 0);
		Shoot(Size);
	}
}

void SRobosimMap::Shoot(const FVector2D& Size)
{
	const auto Ed = Editor.Pin();
	const FIntPoint Pixels(FMath::Clamp(FMath::CeilToInt(Size.X * Margin / 8) * 8, 64, 2048), FMath::Clamp(FMath::CeilToInt(Size.Y * Margin / 8) * 8, 64, 2048));
	if (!Target.IsValid())
	{
		Target.Reset(NewObject<UTextureRenderTarget2D>());
		Target->RenderTargetFormat = RTF_RGBA8;
		Target->bForceLinearGamma = false;
		Target->InitAutoFormat(Pixels.X, Pixels.Y);
		Brush.SetResourceObject(Target.Get());
	}
	else if (Target->SizeX != Pixels.X || Target->SizeY != Pixels.Y) Target->ResizeTarget(Pixels.X, Pixels.Y), Settle = Settling;
	Brush.ImageSize = FVector2D(Pixels);
	if (!Capture.IsValid())
	{
		USceneCaptureComponent2D* C = NewObject<USceneCaptureComponent2D>(Ed->World());
		C->TextureTarget = Target.Get();
		C->ProjectionType = ECameraProjectionMode::Orthographic;
		C->bCaptureEveryFrame = C->bCaptureOnMovement = false;
		C->bAlwaysPersistRenderingState = true;
		C->CaptureSource = SCS_FinalColorLDR;
		FPostProcessSettings& P = C->PostProcessSettings;
		P.bOverride_DynamicGlobalIlluminationMethod = P.bOverride_ReflectionMethod = true;
		P.DynamicGlobalIlluminationMethod = EDynamicGlobalIlluminationMethod::Lumen;
		P.ReflectionMethod = EReflectionMethod::None;
		P.bOverride_AutoExposureSpeedUp = P.bOverride_AutoExposureSpeedDown = true;
		P.AutoExposureSpeedUp = P.AutoExposureSpeedDown = 60;
		P.bOverride_VignetteIntensity = true, P.VignetteIntensity = 0;
		C->RegisterComponent(); // sets all flags back
		// From so far above, air and clouds would lie over everything.
		C->ShowFlags.SetFog(false), C->ShowFlags.SetVolumetricFog(false), C->ShowFlags.SetAtmosphere(false), C->ShowFlags.SetCloud(false);
		C->ShowFlags.SetMotionBlur(false), C->ShowFlags.SetBloom(false), C->ShowFlags.SetLensFlares(false), C->ShowFlags.SetTemporalAA(true);
		Capture = C;
	}
	ShotCenter = Center;
	ShotSize = FVector2D(Pixels) * (Size.X * Margin / Pixels.X) * Scale;
	Capture->OrthoWidth = ShotSize.X;
	Capture->SetWorldLocationAndRotation(FVector(Center, Top + 3000), FRotator(-90, -90, 0)); // north, which is -y here, is up
	Capture->bCameraCutThisFrame = Settle == Settling - 1;
	Capture->CaptureScene();
	++Shots;
}

int32 SRobosimMap::OnPaint(const FPaintArgs&, const FGeometry& G, const FSlateRect&, FSlateWindowElementList& Out, int32 Layer, const FWidgetStyle&, bool) const
{
	const auto Ed = Editor.Pin();
	if (!Ed || !Ed->World()) return Layer;
	const FVector2D Size(G.GetLocalSize());
	FSlateDrawElement::MakeBox(Out, Layer, G.ToPaintGeometry(), White(), ESlateDrawEffect::None, FLinearColor(0.02f, 0.024f, 0.03f));
	if (Shots && ShotSize.X > 0)
	{
		const FVector2D From = ToMap(G, FVector(ShotCenter - ShotSize / 2, 0));
		FSlateDrawElement::MakeBox(Out, Layer + 1, G.ToPaintGeometry(FVector2f(ShotSize / Scale), FSlateLayoutTransform(FVector2f(From))), &Brush, ESlateDrawEffect::NoBlending | ESlateDrawEffect::NoGamma);
	}
	const auto Line = [&](const TArray<FVector2D>& Points, const FLinearColor& Color, float Thick)
	{
		TArray<FVector2f> P;
		for (const FVector2D& Q : Points) P.Add(FVector2f(Q));
		FSlateDrawElement::MakeLines(Out, Layer + 2, G.ToPaintGeometry(), P, ESlateDrawEffect::None, Color, true, Thick);
	};
	const auto Say = [&](const FVector2D& At, const FString& Text, const FLinearColor& Color, int32 Points = 9, bool bBold = true)
	{
		for (const FVector2D& Off : {FVector2D(1, 1), FVector2D(0, 0)})
			FSlateDrawElement::MakeText(Out, Layer + 4, G.ToPaintGeometry(FVector2f(400, 20), FSlateLayoutTransform(FVector2f(At + Off))), Text, Font(Points, bBold), ESlateDrawEffect::None, Off.X > 0 ? FLinearColor(0, 0, 0, 0.8f) : Color);
	};
	const auto Way = [&](const TArray<FVector>& Points, const FLinearColor& Color, float Thick)
	{
		TArray<FVector2D> P;
		for (const FVector& Q : Points)
			if (const FVector2D M = ToMap(G, Q); P.IsEmpty() || FVector2D::Distance(P.Last(), M) > 1.5) P.Add(M);
		if (P.Num() > 1) Line(P, Color, Thick);
	};

	for (const auto& [Name, Points] : Ed->Trails) Way(Points, Ed->Trails.Num() > 1 ? Ed->TrailColor(Name) : Accent, Name == Ed->Selected ? 4 : 2);
	for (const auto& [Name, Plan] : Ed->Plans)
	{
		const bool bNow = Name == Ed->Planning || Name == Ed->Selected;
		const FLinearColor Color = bNow ? FLinearColor(0.25f, 0.8f, 1) : FLinearColor(0.75f, 0.78f, 0.85f, 0.7f);
		TArray<FVector> Points;
		for (const auto& S : Plan.Stops) Points.Add(S.At);
		Way(Points, FLinearColor(0, 0, 0, 0.6f), 5), Way(Points, Color, 2.5f);
		if (FTransform At; Points.Num() && Ed->Pose(Name, At)) Way({At.GetLocation(), Points[0]}, Color.CopyWithNewOpacity(0.35f), 1.5f);
		for (int32 I = 0; I < Plan.Stops.Num(); ++I)
		{
			const FVector2D M = ToMap(G, Points[I]);
			const float Wide = Name == Ed->Planning ? 12 : 8;
			for (const float W : {Wide + 3, Wide})
				FSlateDrawElement::MakeBox(Out, Layer + 3, G.ToPaintGeometry(FVector2f(W, W), FSlateLayoutTransform(FVector2f(M) - FVector2f(W, W) / 2)), White(), ESlateDrawEffect::None, W > Wide ? FLinearColor(0, 0, 0, 0.7f) : Color);
			if (bNow) Say(M + FVector2D(9, -17), FString::Printf(TEXT("%d  %.0f m"), I + 1, Plan.Stops[I].Height()), FLinearColor::White);
		}
	}
	if (Ed->Drawing == FRobosimEditor::EDraw::Walls)
	{
		TArray<FVector> Foot = Ed->Corners;
		if (Ed->Aim) Foot.Add(*Ed->Aim);
		Way(Foot, Accent, 3);
		for (int32 I = 1; I < Foot.Num(); ++I) Say(ToMap(G, (Foot[I - 1] + Foot[I]) / 2), FString::Printf(TEXT("%.2f m"), FVector::Dist(Foot[I - 1], Foot[I]) / 100), FLinearColor::White);
	}
	Way(Ed->Route, Accent, 2);
	for (const auto& One : Ed->Links) Way({One.A, One.B}, One.Loss > 0.5 ? Red : One.Loss > 0.05 || One.Margin < 6 ? Middling : Good, 2);
	// Where the window looks from, and how wide it sees.
	{
		FVector Eye, Left, Right;
		Ed->Ray(FVector2D(0, 0.5), Eye, Left), Ed->Ray(FVector2D(1, 0.5), Eye, Right);
		const FVector2D From = ToMap(G, Eye);
		const double Long = 46;
		Line({From + FVector2D(Left).GetSafeNormal() * Long, From, From + FVector2D(Right).GetSafeNormal() * Long}, FLinearColor(0.75f, 0.9f, 1, 0.9f), 1.5f);
	}
	TArray<FString> Marked = Vehicles;
	if (!Ed->Selected.IsEmpty()) Marked.AddUnique(Ed->Selected);
	for (const FString& Name : Marked)
	{
		FTransform At;
		if (!Ed->Pose(Name, At)) continue;
		const FVector2D M = ToMap(G, At.GetLocation());
		const FVector2D Nose = FVector2D(At.TransformVectorNoScale(FVector(1, 0, 0))).GetSafeNormal(), Side(-Nose.Y, Nose.X);
		const bool bChosen = Name == Ed->Selected;
		const FLinearColor Color = bChosen ? Accent : FLinearColor::White;
		if (Vehicles.Contains(Name))
			for (const float Thick : {5.f, 2.f}) Line({M + Nose * 12, M - Nose * 8 + Side * 8, M - Nose * 4, M - Nose * 8 - Side * 8, M + Nose * 12}, Thick > 3 ? FLinearColor(0, 0, 0, 0.7f) : Color, Thick);
		else Line({M + FVector2D(-7, 0), M + FVector2D(0, -7), M + FVector2D(7, 0), M + FVector2D(0, 7), M + FVector2D(-7, 0)}, Color, 2);
		Say(M + FVector2D(13, -8), Ed->FlightOf(Name) ? FString::Printf(TEXT("%s  %.0f m"), *Name, At.GetLocation().Z / 100) : Name, Color);
	}

	// How long is what, and where is the mouse.
	double Long = 1;
	for (int32 I = 0; I < 15; ++I) // 1, 2, 5, 10 ...
		if (const double Step = FMath::Pow(10.0, I / 3) * (I % 3 == 0 ? 1 : I % 3 == 1 ? 2 : 5); Step * 100 / Scale < 130) Long = Step;
	const FVector2D Corner(12, Size.Y - 14);
	const double Wide = Long * 100 / Scale;
	for (const float Thick : {4.f, 2.f}) Line({Corner + FVector2D(0, -5), Corner, Corner + FVector2D(Wide, 0), Corner + FVector2D(Wide, -5)}, Thick > 3 ? FLinearColor(0, 0, 0, 0.7f) : FLinearColor::White, Thick);
	Say(Corner + FVector2D(4, -20), FString::Printf(TEXT("%g m"), Long), FLinearColor::White);
	const FVector2D North(Size.X - 20, 14);
	Line({North + FVector2D(-5, 14), North, North + FVector2D(5, 14)}, FLinearColor::White, 2), Say(North + FVector2D(-4, 16), TEXT("N"), FLinearColor::White);
	if (Mouse)
	{
		const FVector P = ToWorld(G, *Mouse);
		FString Text = FString::Printf(TEXT("%.1f, %.1f"), P.X / 100, -P.Y / 100);
		if (double La, Lo; Ed->OnEarth(P, La, Lo)) Text += FString::Printf(TEXT("   %.6f, %.6f"), La, Lo);
		const auto Measure = FSlateApplication::Get().GetRenderer()->GetFontMeasureService();
		Say(FVector2D(Size.X - Measure->Measure(Text, Font(9, true)).X - 10, Size.Y - 24), Text, FLinearColor::White);
	}
	return Layer + 5;
}

FReply SRobosimMap::OnMouseButtonDown(const FGeometry& G, const FPointerEvent& E)
{
	const auto Ed = Editor.Pin();
	if (!Ed) return FReply::Unhandled();
	const FVector2D Local(G.AbsoluteToLocal(E.GetScreenSpacePosition()));
	if (E.GetEffectingButton() == EKeys::RightMouseButton)
	{
		if (Ed->Drawing == FRobosimEditor::EDraw::Walls) { Ed->EndWalls(false); return FReply::Handled(); }
		if (!Ed->Planning.IsEmpty())
		{
			if (const int32 Stop = PlanStop(G, Local); Stop != INDEX_NONE) Ed->PlanRemove(Stop);
			return FReply::Handled();
		}
		if (!Ed->FlightOf(Ed->Selected)) Ed->Say(TEXT("Select a vehicle that flies with PX4: a right click on the map sends it there"), true);
		else if (FVector Point; Ground(ToWorld(G, Local), Point), true) Ed->FlyTo(Point);
		return FReply::Handled();
	}
	if (E.GetEffectingButton() != EKeys::LeftMouseButton && E.GetEffectingButton() != EKeys::MiddleMouseButton) return FReply::Unhandled();
	Held = Local, bDragged = false;
	if (E.GetEffectingButton() == EKeys::LeftMouseButton) Ed->PlanHeld = PlanStop(G, Local); // a drag moves this point, not the map
	return FReply::Handled().CaptureMouse(SharedThis(this));
}

FReply SRobosimMap::OnMouseButtonUp(const FGeometry& G, const FPointerEvent& E)
{
	const auto Ed = Editor.Pin();
	if (!Held) return FReply::Unhandled();
	Held.Reset();
	const bool bHadStop = Ed && Ed->PlanHeld != INDEX_NONE;
	if (Ed) Ed->PlanHeld = INDEX_NONE;
	if (Ed && !bDragged && E.GetEffectingButton() == EKeys::LeftMouseButton)
	{
		const FVector Under = ToWorld(G, FVector2D(G.AbsoluteToLocal(E.GetScreenSpacePosition())));
		FVector Point;
		if (Ed->Drawing == FRobosimEditor::EDraw::Walls)
		{
			Ground(Under, Point);
			if (Ed->Corners.Num()) Point.Z = Ed->Corners[0].Z;
			Ed->DrawAt(Ed->Straight(Point), Ed->Corners.Num() > 2 && FVector2D::Distance(ToMap(G, Ed->Corners[0]), ToMap(G, Under)) < 12);
		}
		else if (Ed->Drawing != FRobosimEditor::EDraw::None)
		{
			if (const FString Name = Ed->Selected.IsEmpty() ? ModelAt(Under) : Ed->Selected; !Name.IsEmpty()) Ed->Select(Name), Ed->Cut(Under);
			else Ed->Say(TEXT("Select walls that were drawn here, then click on one of them"), true);
		}
		else if (!Ed->Planning.IsEmpty())
		{
			Ground(Under, Point);
			if (!bHadStop) Ed->PlanPress([&](const FVector& P, FVector2D& At) { At = ToMap(G, P); return true; }, ToMap(G, Under), Point), Ed->PlanHeld = INDEX_NONE;
		}
		else if (Ed->bFlyTo)
		{
			Ground(Under, Point);
			Ed->FlyTo(Point);
		}
		else if (const FString Name = ModelAt(Under); !Name.IsEmpty()) Ed->Select(Name);
	}
	return FReply::Handled().ReleaseMouseCapture();
}

FReply SRobosimMap::OnMouseButtonDoubleClick(const FGeometry& G, const FPointerEvent& E)
{
	const auto Ed = Editor.Pin();
	if (!Ed || E.GetEffectingButton() != EKeys::LeftMouseButton) return FReply::Unhandled();
	if (const FString Name = ModelAt(ToWorld(G, FVector2D(G.AbsoluteToLocal(E.GetScreenSpacePosition())))); !Name.IsEmpty()) Ed->Select(Name), Ed->Focus();
	return FReply::Handled();
}

FReply SRobosimMap::OnMouseMove(const FGeometry& G, const FPointerEvent& E)
{
	const FVector2D Local(G.AbsoluteToLocal(E.GetScreenSpacePosition()));
	Mouse = Local;
	const auto Ed = Editor.Pin();
	if (Ed && Ed->Drawing == FRobosimEditor::EDraw::Walls)
	{
		FVector Point;
		Ground(ToWorld(G, Local), Point);
		if (Ed->Corners.Num()) Point.Z = Ed->Corners[0].Z;
		Ed->Aim = Ed->Straight(Point);
	}
	if (!Held) return FReply::Unhandled();
	if (Ed && Ed->PlanHeld != INDEX_NONE)
	{
		if (bDragged || FVector2D::Distance(Local, *Held) > 4) bDragged = true, Ed->PlanMove(ToWorld(G, Local));
		return FReply::Handled();
	}
	if (bDragged || FVector2D::Distance(Local, *Held) > 4)
	{
		bDragged = true, bFollow = false;
		Center -= (Local - *Held) * Scale;
		Held = Local;
	}
	return FReply::Handled();
}

FReply SRobosimMap::OnMouseWheel(const FGeometry& G, const FPointerEvent& E)
{
	const FVector2D Local(G.AbsoluteToLocal(E.GetScreenSpacePosition()));
	if (const int32 Stop = PlanStop(G, Local); Stop != INDEX_NONE)
	{
		Editor.Pin()->PlanRaise(Stop, E.GetWheelDelta());
		return FReply::Handled();
	}
	// What is under the mouse stays there.
	const FVector Under = ToWorld(G, Local);
	Zoom(E.GetWheelDelta());
	if (!bFollow) Center += FVector2D(Under - ToWorld(G, Local));
	return FReply::Handled();
}

void SRobosimMap::OnMouseLeave(const FPointerEvent& E)
{
	SLeafWidget::OnMouseLeave(E);
	Mouse.Reset();
}
