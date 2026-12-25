#include "RobosimEditorUi.h"

#include "Widgets/Input/SSlider.h"

#include "Algo/BinarySearch.h"
#include "Brushes/SlateColorBrush.h"
#include "Brushes/SlateRoundedBoxBrush.h"
#include "Fonts/FontMeasure.h"
#include "Framework/Application/SlateApplication.h"
#include "Misc/Paths.h"
#include "Rendering/DrawElements.h"
#include "Styling/CoreStyle.h"
#include "Types/SlateStructs.h"
#include "Widgets/Images/SImage.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SEditableTextBox.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScaleBox.h"
#include "Widgets/Layout/SScrollBox.h"
#include "Widgets/Layout/SUniformGridPanel.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/SLeafWidget.h"
#include "Widgets/SOverlay.h"
#include "Widgets/Text/STextBlock.h"

#define LOCTEXT_NAMESPACE "RobosimEditor"

namespace
{
	const FLinearColor Accent(1.f, 0.36f, 0.03f);
	const FLinearColor Ink(0.78f, 0.80f, 0.84f), Faint(0.32f, 0.35f, 0.40f);
	const FLinearColor Red(0.90f, 0.06f, 0.06f), Green(0.12f, 0.62f, 0.05f), Blue(0.05f, 0.22f, 1.f);

	const FSlateBrush* Panel() { static const FSlateRoundedBoxBrush B(FLinearColor(0.012f, 0.014f, 0.018f, 0.93f), 8.f); return &B; }
	const FSlateBrush* White() { static const FSlateRoundedBoxBrush B(FLinearColor::White, 4.f); return &B; }
	const FSlateBrush* CardBrush() { static const FSlateRoundedBoxBrush B(FLinearColor(0.03f, 0.034f, 0.042f, 1.f), 5.f); return &B; }
	const FSlateBrush* Shade() { static const FSlateColorBrush B(FLinearColor(0, 0, 0, 0.55f)); return &B; }

	FSlateFontInfo Font(int32 Size = 10, bool bBold = false) { return FCoreStyle::GetDefaultFontStyle(bBold ? "Bold" : "Regular", Size); }

	const FButtonStyle& ButtonStyle()
	{
		static const FButtonStyle Style = FButtonStyle()
			.SetNormal(FSlateRoundedBoxBrush(FLinearColor(0.045f, 0.05f, 0.062f), 5.f))
			.SetHovered(FSlateRoundedBoxBrush(FLinearColor(0.085f, 0.095f, 0.115f), 5.f))
			.SetPressed(FSlateRoundedBoxBrush(FLinearColor(0.025f, 0.03f, 0.036f), 5.f))
			.SetDisabled(FSlateRoundedBoxBrush(FLinearColor(0.02f, 0.023f, 0.028f), 5.f))
			.SetNormalPadding(0).SetPressedPadding(0);
		return Style;
	}

	const FTableRowStyle& RowStyle()
	{
		static const FTableRowStyle Style = []
		{
			const FSlateColorBrush None(FLinearColor::Transparent);
			const FSlateRoundedBoxBrush Over(FLinearColor(0.05f, 0.056f, 0.07f), 4.f), Chosen(Accent * 0.45f, 4.f);
			FTableRowStyle S = FCoreStyle::Get().GetWidgetStyle<FTableRowStyle>("TableView.Row");
			S.SetEvenRowBackgroundBrush(None).SetOddRowBackgroundBrush(None);
			S.SetEvenRowBackgroundHoveredBrush(Over).SetOddRowBackgroundHoveredBrush(Over);
			S.SetActiveBrush(Chosen).SetActiveHoveredBrush(Chosen).SetInactiveBrush(Chosen).SetInactiveHoveredBrush(Chosen);
			S.SetSelectorFocusedBrush(None);
			S.SetTextColor(Ink).SetSelectedTextColor(FLinearColor::White);
			return S;
		}();
		return Style;
	}

	const FEditableTextBoxStyle& TextStyle()
	{
		static const FEditableTextBoxStyle Style = []
		{
			const FSlateRoundedBoxBrush Back(FLinearColor(0.004f, 0.005f, 0.007f), 4.f), Active(FLinearColor(0.004f, 0.005f, 0.007f), 4.f, Accent, 1.f);
			FEditableTextBoxStyle S = FCoreStyle::Get().GetWidgetStyle<FEditableTextBoxStyle>("NormalEditableTextBox");
			S.SetBackgroundImageNormal(Back).SetBackgroundImageHovered(Back).SetBackgroundImageFocused(Active).SetBackgroundImageReadOnly(Back);
			S.SetForegroundColor(Ink).SetFocusedForegroundColor(FLinearColor::White).SetPadding(FMargin(7, 4)).SetFont(Font());
			S.SetBackgroundColor(FLinearColor::White);
			return S;
		}();
		return Style;
	}

	TSharedRef<SWidget> Label(const FText& Text, int32 Size = 10, bool bBold = false, FLinearColor Color = Ink)
	{
		return SNew(STextBlock).Text(Text).Font(Font(Size, bBold)).ColorAndOpacity(Color);
	}

	TSharedRef<SWidget> Button(const TAttribute<FText>& Text, const FText& Tip, TFunction<void()> Action,
		TAttribute<bool> Enabled = true, TAttribute<bool> On = false, bool bSmall = false)
	{
		return SNew(SButton).ButtonStyle(&ButtonStyle()).ContentPadding(bSmall ? FMargin(4, 4) : FMargin(12, 6)).IsFocusable(false).ToolTipText(Tip)
			.HAlign(HAlign_Center).VAlign(VAlign_Center).IsEnabled(Enabled)
			.OnClicked_Lambda([Action = MoveTemp(Action)] { Action(); return FReply::Handled(); })
			[
				SNew(STextBlock).Text(Text).Font(bSmall ? Font(8) : Font(10, true))
				.ColorAndOpacity_Lambda([On, Enabled] { return FSlateColor(On.Get() ? Accent : Enabled.Get() ? Ink : Faint); })
			];
	}

	/** A model on its way from the library into the scene. */
	class FAssetDrag : public FDragDropOperation
	{
	public:
		DRAG_DROP_OPERATOR_TYPE(FAssetDrag, FDragDropOperation)
		TSharedPtr<FRobosimEditor::FAsset> Asset;
		static TSharedRef<FAssetDrag> New(TSharedPtr<FRobosimEditor::FAsset> Asset)
		{
			TSharedRef<FAssetDrag> Drag = MakeShared<FAssetDrag>();
			Drag->Asset = Asset;
			Drag->Construct();
			return Drag;
		}
		virtual TSharedPtr<SWidget> GetDefaultDecorator() const override
		{
			return SNew(SBorder).BorderImage(Panel()).Padding(FMargin(10, 6))[Label(FText::FromString(Asset->Name), 10, true)];
		}
	};

	// The sliders of the weather go from 0 to 1. Fog: 20 km down to 20 m of visibility, in
	// equal steps for the eye. Rain: up to 50 mm/h, finer at the beginning.
	rs_weather ToWeather(const double* S)
	{
		return {S[0] < 0.005 ? 0 : 20000 * FMath::Pow(0.001, S[0]), 50 * S[1] * S[1], S[2], S[3], 10 * S[4] * S[4], S[5]};
	}

	void FromWeather(const rs_weather& W, double* S)
	{
		S[0] = W.visibility > 0 ? FMath::Clamp(FMath::Loge(W.visibility / 20000) / FMath::Loge(0.001), 0.005, 1.0) : 0;
		S[1] = FMath::Clamp(FMath::Sqrt(W.rain / 50), 0.0, 1.0);
		S[2] = W.clouds;
		S[3] = W.wet;
		S[4] = FMath::Clamp(FMath::Sqrt(W.snow / 10), 0.0, 1.0);
		S[5] = W.snow_cover;
	}

	FText WeatherText(const rs_weather& W, int32 K)
	{
		if (K == 0) return FText::FromString(W.visibility <= 0 ? TEXT("clear") : W.visibility >= 1000 ? FString::Printf(TEXT("see %.1f km"), W.visibility / 1000)
			: FString::Printf(TEXT("see %.0f m"), W.visibility));
		if (K == 1 || K == 4) return FText::FromString(FString::Printf(TEXT("%.1f mm/h"), K == 1 ? W.rain : W.snow));
		return FText::FromString(FString::Printf(TEXT("%.0f %%"), 100 * (K == 2 ? W.clouds : K == 3 ? W.wet : W.snow_cover)));
	}
}

/** The wind over time: a whole recording, or the last minute. The line stands at the present. */
class SWindPane : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SWindPane) {}
	SLATE_END_ARGS()
	void Construct(const FArguments&, TSharedRef<FRobosimEditor> InEditor)
	{
		Editor = InEditor;
		SetClipping(EWidgetClipping::ClipToBounds);
	}
	virtual FVector2D ComputeDesiredSize(float) const override { return FVector2D(200, 96); }
	virtual void Tick(const FGeometry&, const double Time, const float) override
	{
		const auto E = Editor.Pin();
		if (!E || !E->World() || Time - Read < 0.1) return;
		const FRobosimRunner* Runner = E->World()->GetRunner();
		const rs_world* W = Runner ? Runner->World() : nullptr;
		if (!W) return;
		Read = Time;
		Speeds.SetNum(180), From.SetNum(180);
		E->World()->GetApi().rs_wind_graph(W, Speeds.Num(), Speeds.GetData(), From.GetData(), &Span, &At);
		bRecord = E->GetWind().record[0] != 0;
	}
	virtual int32 OnPaint(const FPaintArgs&, const FGeometry& G, const FSlateRect&, FSlateWindowElementList& Out, int32 Layer, const FWidgetStyle&, bool) const override
	{
		const FVector2f Size = G.GetLocalSize();
		auto Text = [&](float X, float Y, const FString& What, const FLinearColor& Color)
		{
			FSlateDrawElement::MakeText(Out, Layer + 3, G.ToPaintGeometry(FVector2f(Size.X, 14), FSlateLayoutTransform(FVector2f(X, Y))), What, Font(8), ESlateDrawEffect::None, Color);
		};
		auto Lines = [&](const TArray<FVector2f>& Points, const FLinearColor& Color, float Width, int32 Above)
		{
			FSlateDrawElement::MakeLines(Out, Layer + Above, G.ToPaintGeometry(), Points, ESlateDrawEffect::None, Color, true, Width);
		};
		if (Speeds.Num() < 2 || Span <= 0) return Layer;
		constexpr float Left = 20, Head = 17, Foot = 15;
		float Most = 2;
		for (const float V : Speeds) if (FMath::IsFinite(V)) Most = FMath::Max(Most, V);
		const float Mark = Most > 20 ? 10 : Most > 8 ? 5 : Most > 4 ? 2 : 1, Top = FMath::CeilToFloat(Most / Mark) * Mark;
		auto Y = [&](float V) { return Head + (1 - V / Top) * (Size.Y - Head - Foot); };
		auto X = [&](double T) { return Left + float(FMath::Clamp(T / Span, 0., 1.)) * (Size.X - Left - 2); };
		for (float V = 0; V <= Top + 0.01f; V += Mark)
		{
			Lines({FVector2f(Left, Y(V)), FVector2f(Size.X, Y(V))}, FLinearColor(0.05f, 0.055f, 0.065f), 1, 0);
			Text(4, Y(V) - 6, FString::Printf(TEXT("%.0f"), V), Faint);
		}
		TArray<FVector2f> Points;
		for (int32 I = 0; I < Speeds.Num(); ++I)
			if (FMath::IsFinite(Speeds[I])) Points.Add(FVector2f(X(Span * I / (Speeds.Num() - 1)), Y(Speeds[I])));
		if (Points.Num() > 1) Lines(Points, FLinearColor(FColor(0x33, 0x8c, 0xed)), 1.5f, 1);
		const int32 Now = FMath::Clamp(FMath::RoundToInt32(At / Span * (Speeds.Num() - 1)), 0, Speeds.Num() - 1);
		if (bRecord) Lines({FVector2f(X(At), Head), FVector2f(X(At), Size.Y - Foot)}, Accent, 1.5f, 2);
		// An arrow as on a map with x to the right: the way the air goes.
		const float Way = FMath::DegreesToRadians(From[Now] + 180);
		const FVector2f Along(FMath::Sin(Way), -FMath::Cos(Way)), Side(-Along.Y, Along.X), Middle(Size.X - 9, 7);
		if (Speeds[Now] > 0.05f)
			Lines({Middle - Along * 6, Middle + Along * 6, Middle + Along * 1.5f + Side * 3.5f, Middle + Along * 6, Middle + Along * 1.5f - Side * 3.5f}, Accent, 1.5f, 2);
		Text(Left, 0, FString::Printf(TEXT("%.1f m/s from %.0f\u00b0"), Speeds[Now], FMath::Fmod(From[Now] + 360.f, 360.f)), Ink);
		Text(Left, Size.Y - 13, bRecord ? FString::Printf(TEXT("%.0f of %.0f s, then again"), At, Span) : FString::Printf(TEXT("the last %.0f s"), Span), Faint);
		return Layer + 4;
	}

private:
	TWeakPtr<FRobosimEditor> Editor;
	TArray<float> Speeds, From;
	double Span = 0, At = 0, Read = 0;
	bool bRecord = false;
};

/** The picture itself: takes the mouse, and paints the selection and its handles. */
class SScenePane : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SScenePane) {}
	SLATE_END_ARGS()

	void Construct(const FArguments&, TSharedRef<FRobosimEditor> InEditor)
	{
		Editor = InEditor;
		SetClipping(EWidgetClipping::ClipToBounds);
	}
	virtual FVector2D ComputeDesiredSize(float) const override { return FVector2D(100, 100); }

	static FVector2D At(const FGeometry& G, const FPointerEvent& E)
	{
		return FVector2D(G.AbsoluteToLocal(E.GetScreenSpacePosition())) / FVector2D(G.GetLocalSize());
	}

	virtual FReply OnMouseButtonDown(const FGeometry& G, const FPointerEvent& E) override
	{
		const auto Ed = Editor.Pin();
		if (!Ed) return FReply::Unhandled();
		const FKey Key = E.GetEffectingButton();
		FReply Reply = FReply::Handled().CaptureMouse(SharedThis(this)).SetUserFocus(GetParentWidget().ToSharedRef(), EFocusCause::Mouse);
		if (Key == EKeys::LeftMouseButton && E.IsShiftDown()) Ed->Grab(At(G, E));
		else if (Key == EKeys::LeftMouseButton) Ed->Pressed(At(G, E), G.GetLocalSize(), E.IsControlDown());
		else if (Key == EKeys::RightMouseButton)
		{
			Ed->bLooking = true;
			Reply.UseHighPrecisionMouseMovement(SharedThis(this));
		}
		else if (Key != EKeys::MiddleMouseButton) return FReply::Unhandled();
		return Reply;
	}
	virtual FReply OnMouseButtonUp(const FGeometry& G, const FPointerEvent& E) override
	{
		const auto Ed = Editor.Pin();
		if (!Ed) return FReply::Unhandled();
		if (E.GetEffectingButton() == EKeys::LeftMouseButton) Ed->Released();
		if (E.GetEffectingButton() == EKeys::RightMouseButton) Ed->bLooking = false;
		return HasMouseCapture() ? FReply::Handled().ReleaseMouseCapture() : FReply::Handled();
	}
	virtual void OnMouseCaptureLost(const FCaptureLostEvent&) override
	{
		if (const auto Ed = Editor.Pin())
		{
			Ed->Released();
			Ed->bLooking = false;
		}
	}
	virtual FReply OnMouseMove(const FGeometry& G, const FPointerEvent& E) override
	{
		const auto Ed = Editor.Pin();
		if (!Ed) return FReply::Unhandled();
		if (Ed->bLooking) Ed->Look(E.GetCursorDelta());
		else if (HasMouseCapture() && E.IsMouseButtonDown(EKeys::MiddleMouseButton)) Ed->Pan(E.GetCursorDelta());
		else Ed->Moved(At(G, E), G.GetLocalSize(), E.IsControlDown());
		return FReply::Handled();
	}
	virtual FReply OnMouseWheel(const FGeometry&, const FPointerEvent& E) override
	{
		if (const auto Ed = Editor.Pin()) Ed->Dolly(E.GetWheelDelta());
		return FReply::Handled();
	}
	virtual FReply OnDragOver(const FGeometry& G, const FDragDropEvent& E) override
	{
		const auto Ed = Editor.Pin();
		if (!Ed || !E.GetOperationAs<FAssetDrag>()) return FReply::Unhandled();
		FVector Point;
		if (Ed->PointUnder(At(G, E), Point)) Ed->DropPoint = Point;
		return FReply::Handled();
	}
	virtual void OnDragLeave(const FDragDropEvent&) override
	{
		if (const auto Ed = Editor.Pin()) Ed->DropPoint.Reset();
	}
	virtual FReply OnDrop(const FGeometry& G, const FDragDropEvent& E) override
	{
		const auto Ed = Editor.Pin();
		const TSharedPtr<FAssetDrag> Drag = E.GetOperationAs<FAssetDrag>();
		if (!Ed || !Drag) return FReply::Unhandled();
		FVector Point;
		if (Ed->PointUnder(At(G, E), Point)) Ed->Add(*Drag->Asset, Point);
		Ed->DropPoint.Reset();
		return FReply::Handled();
	}

	virtual int32 OnPaint(const FPaintArgs&, const FGeometry& G, const FSlateRect&, FSlateWindowElementList& Out, int32 Layer,
		const FWidgetStyle&, bool) const override
	{
		const auto Ed = Editor.Pin();
		if (!Ed || !Ed->World()) return Layer;
		const FVector2D Size = G.GetLocalSize();
		// Lines with a dark edge, so that they are seen on any ground.
		auto Line = [&](const TArray<FVector>& Points, const FLinearColor& Color, float Width, int32 Above = 0)
		{
			TArray<FVector2f> Run;
			auto Flush = [&]
			{
				if (Run.Num() > 1)
				{
					FSlateDrawElement::MakeLines(Out, Layer + Above, G.ToPaintGeometry(), Run, ESlateDrawEffect::None, FLinearColor(0, 0, 0, 0.45f * Color.A), true, Width + 2);
					FSlateDrawElement::MakeLines(Out, Layer + Above + 1, G.ToPaintGeometry(), Run, ESlateDrawEffect::None, Color, true, Width);
				}
				Run.Reset();
			};
			for (const FVector& P : Points)
			{
				FVector2D S;
				if (!Ed->Project(P, S)) Flush();
				// Slate stops the program at a line without a length.
				else if (Run.IsEmpty() || FVector2f::Distance(Run.Last(), FVector2f(S * Size)) > 0.1f) Run.Add(FVector2f(S * Size));
			}
			Flush();
		};

		FTransform Pose;
		for (const FString& Name : Ed->Selection())
		{
			const FBox Box = Ed->World()->ModelBox(Name);
			if (!Box.IsValid || !Ed->Pose(Name, Pose)) continue;
			// Only the corners: the model stays free to look at.
			const FVector E = Box.GetSize(), M = Box.Min;
			for (int32 C = 0; C < 8; ++C)
			{
				const FVector Corner = M + E * FVector(C & 1, (C >> 1) & 1, (C >> 2) & 1);
				for (int32 K = 0; K < 3; ++K)
				{
					FVector Way = FVector::ZeroVector;
					Way[K] = ((C >> K) & 1 ? -1 : 1) * E[K] * 0.22;
					Line({Pose.TransformPosition(Corner), Pose.TransformPosition(Corner + Way)}, Accent, 2);
				}
			}
		}
		if (Ed->Pose(Ed->Selected, Pose))
		{
			using EHandle = FRobosimEditor::EHandle;
			for (const EHandle H : {EHandle::Ground, EHandle::X, EHandle::Y, EHandle::Z})
			{
				if (Ed->Grabbed != EHandle::None && Ed->Grabbed != H) continue;
				const bool bHot = Ed->Grabbed == H || Ed->Hover == H;
				const FLinearColor Color = bHot ? FLinearColor(1, 0.75f, 0.05f) : H == EHandle::X ? Red : H == EHandle::Y ? Green : H == EHandle::Z ? Blue : Ink;
				const TArray<FVector> Points = Ed->HandleLine(H);
				const bool bArrow = Points.Num() == 2;
				Line(Points, Color, bArrow ? 5 : 3, 2);
				FVector2D From, To;
				if (!bArrow || !Ed->Project(Points[0], From) || !Ed->Project(Points[1], To)) continue;
				From *= Size, To *= Size;
				const FVector2D Way = (To - From).GetSafeNormal(), Side(-Way.Y, Way.X);
				if ((To - From).Size() < 12) continue;
				// A solid head: ever shorter lines across the arrow.
				for (int32 I = 0; I <= 16; ++I)
				{
					const FVector2D P = To + Way * I, W = Side * 8 * (1 - I / 16.0);
					FSlateDrawElement::MakeLines(Out, Layer + 4, G.ToPaintGeometry(), TArray<FVector2f>{FVector2f(P - W), FVector2f(P + W)}, ESlateDrawEffect::None, Color, true, 2);
				}
				const TCHAR* Letter = H == EHandle::X ? TEXT("X") : H == EHandle::Y ? TEXT("Y") : TEXT("Z");
				FSlateDrawElement::MakeText(Out, Layer + 5, G.ToPaintGeometry(FVector2f(20, 20), FSlateLayoutTransform(FVector2f(To + Way * 27 - FVector2D(4, 8)))),
					FString(Letter), Font(10, true), ESlateDrawEffect::None, FLinearColor::White);
			}
		}
		if (const TArray<FVector> Rope = Ed->Hands.Rope(*Ed->World()); Rope.Num())
		{
			Line(Rope, Accent, 3);
			FVector2D Hand;
			if (Ed->Project(Rope[1], Hand))
				FSlateDrawElement::MakeBox(Out, Layer + 4, G.ToPaintGeometry(FVector2f(10, 10), FSlateLayoutTransform(FVector2f(Hand * Size - FVector2D(5, 5)))), White(), ESlateDrawEffect::None, Accent);
		}
		auto Say = [&](const FVector& Where, const FString& What, const FLinearColor& Color, FVector2D Off = FVector2D(7, -15))
		{
			FVector2D P;
			if (!Ed->Project(Where, P)) return;
			for (const int32 Shade : {1, 0}) // readable on any ground
				FSlateDrawElement::MakeText(Out, Layer + 5, G.ToPaintGeometry(FVector2f(300, 16), FSlateLayoutTransform(FVector2f(P * Size + Off + FVector2D(Shade, Shade)))),
					What, Font(9, true), ESlateDrawEffect::None, Shade ? FLinearColor(0, 0, 0, 0.8f) : Color);
		};
		auto Dot = [&](const FVector& Where, float Wide, const FLinearColor& Color)
		{
			FVector2D P;
			if (Ed->Project(Where, P))
				FSlateDrawElement::MakeBox(Out, Layer + 4, G.ToPaintGeometry(FVector2f(Wide, Wide), FSlateLayoutTransform(FVector2f(P * Size - FVector2D(Wide, Wide) / 2))), White(), ESlateDrawEffect::None, Color);
		};
		const TArray<rs_frame>& Frames = Ed->Insight.Frames();
		const double Long = FMath::Clamp(Ed->World()->ModelBox(Ed->Selected).GetSize().GetMax() * 0.12, 2.0, 60.0);
		const bool bNames = Frames.Num() <= 40;
		for (const rs_frame& F : Frames)
		{
			const FVector At = RobosimFrames::Position(F.pose.p);
			// The frames of the simulation are right-handed: its axes, one by one.
			const FQuat Q = RobosimFrames::Rotation(F.pose.q);
			auto Way = [&](double X, double Y, double Z) { const double V[3] = {X, Y, Z}; return Q.RotateVector(RobosimFrames::Direction(V)); };
			const FString Name = UTF8_TO_TCHAR(F.name);
			if (F.kind == RS_FRAME_LINK || F.kind == RS_FRAME_SENSOR)
			{
				const double L = F.kind == RS_FRAME_LINK ? Long : Long * 0.5;
				Line({At, At + Way(L, 0, 0)}, Red, 2), Line({At, At + Way(0, L, 0)}, Green, 2), Line({At, At + Way(0, 0, L)}, Blue, 2);
				if (bNames) Say(At, Name, F.kind == RS_FRAME_LINK ? FLinearColor::White : Ink);
			}
			else if (F.kind == RS_FRAME_JOINT)
			{
				const FVector Turn = Way(F.axis[0], F.axis[1], F.axis[2]) * Long * 0.9;
				if (Turn.IsNearlyZero()) continue;
				Line({At - Turn, At + Turn}, Accent, 3);
				Dot(At + Turn, 7, Accent);
				if (bNames) Say(At + Turn, Name, FLinearColor(1, 0.6f, 0.3f), FVector2D(9, -4));
			}
			else
			{
				const FLinearColor Pale(1, 0.85f, 0.35f, 0.8f);
				const FVector S(F.size[0] * 50, F.size[1] * 50, F.size[2] * 50);
				for (int32 C = 0; C < 8; ++C)
					for (int32 K = 0; K < 3; ++K)
						if (!(C >> K & 1) && !S.IsNearlyZero())
						{
							auto Corner = [&](int32 N) { return At + Way(N & 1 ? S.X : -S.X, N & 2 ? S.Y : -S.Y, N & 4 ? S.Z : -S.Z); };
							Line({Corner(C), Corner(C | 1 << K)}, Pale, 1);
						}
				Dot(At, 7, Pale);
				if (bNames) Say(At, FString::Printf(TEXT("%.3g kg"), F.mass), Pale, FVector2D(7, 1));
			}
		}
		const TArray<rs_contact>& Contacts = Ed->Insight.Contacts();
		double Strongest = 0;
		for (const rs_contact& C : Contacts) Strongest = FMath::Max(Strongest, FMath::Sqrt(C.force[0] * C.force[0] + C.force[1] * C.force[1] + C.force[2] * C.force[2]));
		for (int32 I = 0; I < FMath::Min(Contacts.Num(), 2000); ++I)
		{
			const rs_contact& C = Contacts[I];
			const FLinearColor Color(0.1f, 0.95f, 0.75f);
			const FVector At = RobosimFrames::Position(C.point), Push = RobosimFrames::Direction(C.force);
			Dot(At, 7, Color);
			if (Strongest <= 0) continue;
			// As long as strong, compared with the strongest one.
			const FVector Tip = At + Push / Strongest * 40;
			Line({At, Tip}, Color, 2);
			if (Contacts.Num() <= 16) Say(Tip, FString::Printf(TEXT("%.*f N"), Push.Size() < 10 ? 2 : 1, Push.Size()), Color);
		}
		if (TArray<FVector> Shown = Ed->Routing.IsEmpty() ? Ed->Route : Ed->Drawn; Shown.Num())
		{
			for (const FVector& P : Shown) Dot(P, 8, Accent);
			if (Ed->Routing.IsEmpty() && Ed->bRouteCloses && Shown.Num() > 2) Shown.Add(FVector(Shown[0]));
			for (int32 I = 1; I < Shown.Num(); ++I) Line({Shown[I - 1], Shown[I]}, Accent, 2);
		}
		for (const auto& V : Ed->Views().Views())
		{
			const TArray<FVector> S = Ed->Sight(*V);
			if (S.Num() != 5) continue;
			const FLinearColor Pale(0.55f, 0.85f, 1, 0.9f);
			for (int32 I = 1; I < 5; ++I) Line({S[0], S[I]}, Pale, 1), Line({S[I], S[I % 4 + 1]}, Pale, 2);
			const FVector Middle = (S[1] + S[2]) / 2, Top = Middle + (Middle - (S[3] + S[4]) / 2) * 0.12; // which side is up
			Line({FMath::Lerp(S[1], S[2], 0.42), Top, FMath::Lerp(S[1], S[2], 0.58)}, Pale, 2);
		}
		for (const FVector& P : Ed->Measured) Dot(P, 9, Accent);
		if (Ed->Measured.Num() == 2)
		{
			const FVector A = Ed->Measured[0], B = Ed->Measured[1];
			Line({A, B}, Accent, 2);
			Say(B, FString::Printf(TEXT("  %.3f m"), FVector::Dist(A, B) / 100), FLinearColor::White);
		}
		if (Ed->DropPoint)
		{
			TArray<FVector> Ring;
			for (int32 I = 0; I <= 48; ++I)
			{
				const double T = I * UE_DOUBLE_TWO_PI / 48;
				Ring.Add(*Ed->DropPoint + FVector(FMath::Cos(T), FMath::Sin(T), 0) * 40);
			}
			Line(Ring, Accent, 3);
			Line({*Ed->DropPoint, *Ed->DropPoint + FVector(0, 0, 60)}, Accent, 3);
		}
		return Layer + 6;
	}

private:
	TWeakPtr<FRobosimEditor> Editor;
};

/** Curves over time. Only numbers of one kind share a strip and its scale: x, y and z of one thing, or the positions of several joints. */
class SCurvePane : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SCurvePane) {}
	SLATE_END_ARGS()
	using FView = FRobosimViews::FView;

	void Construct(const FArguments&, TSharedPtr<FView> InView)
	{
		View = InView;
		SetClipping(EWidgetClipping::ClipToBounds);
	}
	virtual FVector2D ComputeDesiredSize(float) const override { return FVector2D(100, 100); }
	virtual FReply OnMouseMove(const FGeometry& G, const FPointerEvent& E) override
	{
		Mouse = G.AbsoluteToLocal(E.GetScreenSpacePosition()).X;
		return FReply::Handled();
	}
	virtual void OnMouseLeave(const FPointerEvent&) override { Mouse = -1; }
	virtual FReply OnMouseWheel(const FGeometry&, const FPointerEvent& E) override
	{
		View->Span = FMath::Clamp(View->Span * FMath::Pow(1.25, -E.GetWheelDelta()), 1.0, 300.0);
		return FReply::Handled();
	}

	static FLinearColor Color(int32 Slot)
	{
		static const FColor Colors[] = {FColor(0x33, 0x8c, 0xed), FColor(0xe7, 0x66, 0x24), FColor(0x00, 0xa8, 0x88), FColor(0xd2, 0x8e, 0x05)};
		return FLinearColor(Colors[Slot % 4]);
	}

	virtual int32 OnPaint(const FPaintArgs&, const FGeometry& G, const FSlateRect&, FSlateWindowElementList& Out, int32 Layer, const FWidgetStyle&, bool) const override
	{
		const FVector2f Size = G.GetLocalSize();
		auto Text = [&](float X, float Y, const FString& What, const FLinearColor& Ink_, int32 Points = 8)
		{
			FSlateDrawElement::MakeText(Out, Layer + 3, G.ToPaintGeometry(FVector2f(Size.X, 14), FSlateLayoutTransform(FVector2f(X, Y))), What, Font(Points), ESlateDrawEffect::None, Ink_);
		};
		auto Wide = [](const FString& What) { return float(FSlateApplication::Get().GetRenderer()->GetFontMeasureService()->Measure(What, Font(8)).X); };
		auto Lines = [&](const TArray<FVector2f>& Points, const FLinearColor& Color, float Width, int32 Above)
		{
			if (Points.Num() > 1) FSlateDrawElement::MakeLines(Out, Layer + Above, G.ToPaintGeometry(), Points, ESlateDrawEffect::None, Color, true, Width);
		};
		TArray<FString> Groups;
		double Newest = -DBL_MAX;
		for (const FView::FCurve& C : View->Curves)
		{
			Groups.AddUnique(Group(C.Name));
			if (C.Samples.Num()) Newest = FMath::Max(Newest, C.Samples.Last().time);
		}
		if (Groups.IsEmpty() || Newest == -DBL_MAX) return Layer;
		constexpr float Left = 50, Right = 6, Head = 15, Foot = 15;
		const float High = (Size.Y - Foot) / Groups.Num(), Across = Size.X - Left - Right;
		const double Oldest = Newest - View->Span;
		const bool bHover = Mouse >= Left && Mouse <= Size.X - Right;
		const double Asked = bHover ? Oldest + (Mouse - Left) / Across * View->Span : Newest;
		for (int32 N = 0; N < Groups.Num(); ++N)
		{
			const float Top = N * High + Head, Bottom = (N + 1) * High - 4;
			double Low = DBL_MAX, Most = -DBL_MAX;
			for (const FView::FCurve& C : View->Curves)
				for (int32 I = C.Samples.Num() - 1; Group(C.Name) == Groups[N] && I >= 0 && C.Samples[I].time >= Oldest; --I)
					if (FMath::IsFinite(C.Samples[I].value)) Low = FMath::Min(Low, C.Samples[I].value), Most = FMath::Max(Most, C.Samples[I].value);
			if (Low > Most) Low = Most = 0;
			// Round numbers on the scale; a number that stands still gets a line in the middle.
			const double Range = FMath::Max3(Most - Low, FMath::Max(FMath::Abs(Low), FMath::Abs(Most)) * 1e-3, 1e-6);
			const double Middle = (Low + Most) / 2;
			Low = Middle - Range * 0.55, Most = Middle + Range * 0.55;
			const double Rough = (Most - Low) / 3, Ten = FMath::Pow(10., FMath::FloorToDouble(FMath::LogX(10., Rough)));
			const double Tick = Ten * (Rough / Ten > 5 ? 10 : Rough / Ten > 2 ? 5 : Rough / Ten > 1 ? 2 : 1);
			auto Y = [&](double V) { return float(Bottom - (V - Low) / (Most - Low) * (Bottom - Top)); };
			const int32 Digits = FMath::Clamp(int32(-FMath::FloorToDouble(FMath::LogX(10., Tick) + 1e-9)), 0, 6);
			for (double V = FMath::CeilToDouble(Low / Tick) * Tick; V <= Most; V += Tick)
			{
				Lines({FVector2f(Left, Y(V)), FVector2f(Size.X - Right, Y(V))}, FLinearColor(0.05f, 0.055f, 0.065f), 1, 0);
				const FString Mark = FString::Printf(TEXT("%.*f"), Digits, FMath::Abs(V) < Tick * 0.01 ? 0. : V);
				Text(Left - 5 - Wide(Mark), Y(V) - 6, Mark, Faint);
			}
			// What all names of the strip have in common stands once, at its right end.
			FString Common;
			bool bCommon = true;
			for (const FView::FCurve& C : View->Curves)
				if (Group(C.Name) == Groups[N]) bCommon = bCommon && (Common.IsEmpty() || Common == Parent(C.Name)), Common = Parent(C.Name);
			if (!bCommon) Common.Reset();
			float X = Left;
			for (const FView::FCurve& C : View->Curves)
			{
				if (Group(C.Name) != Groups[N]) continue;
				// Several samples on one pixel: their lowest and highest are enough.
				TArray<FVector2f> Points;
				int32 First = Algo::LowerBoundBy(C.Samples, Oldest, [](const rs_sample& S) { return S.time; });
				for (int32 I = First; I < C.Samples.Num();)
				{
					const int32 Column = int32((C.Samples[I].time - Oldest) / View->Span * Across);
					int32 Lowest = I, Highest = I, J = I;
					for (; J < C.Samples.Num() && int32((C.Samples[J].time - Oldest) / View->Span * Across) == Column; ++J)
					{
						if (C.Samples[J].value < C.Samples[Lowest].value) Lowest = J;
						if (C.Samples[J].value > C.Samples[Highest].value) Highest = J;
					}
					for (const int32 K : {FMath::Min(Lowest, Highest), FMath::Max(Lowest, Highest)})
					{
						const FVector2f P(Left + float((C.Samples[K].time - Oldest) / View->Span * Across), Y(C.Samples[K].value));
						// Slate stops the program at a line without a length.
						if (FMath::IsFinite(P.Y) && (Points.IsEmpty() || FVector2f::Distance(Points.Last(), P) > 0.1f)) Points.Add(P);
					}
					I = J;
				}
				Lines(Points, Color(C.Slot), 2, 1);
				// The legend tells the values, at the mouse or the newest ones.
				const int32 At = FMath::Clamp(int32(Algo::LowerBoundBy(C.Samples, Asked, [](const rs_sample& S) { return S.time; })), 0, C.Samples.Num() - 1);
				FString Name = C.Name;
				if (!Common.IsEmpty()) Name.RightChopInline(Common.Len() + 1);
				const FString Told = Name + (C.Samples.Num() ? FString::Printf(TEXT("  %.4g"), C.Samples[At].value) : FString());
				Lines({FVector2f(X, N * High + 7), FVector2f(X + 10, N * High + 7)}, Color(C.Slot), 3, 2);
				Text(X + 14, N * High, Told, Ink);
				X += 14 + Wide(Told) + 12;
			}
			if (X + Wide(Common) < Size.X - Right) Text(Size.X - Right - Wide(Common), N * High, Common, Faint);
		}
		if (bHover) Lines({FVector2f(Mouse, Head), FVector2f(Mouse, Size.Y - Foot)}, Faint, 1, 2);
		Text(Left, Size.Y - 13, FString::Printf(TEXT("-%.3g s"), View->Span), Faint);
		const FString Now = FString::Printf(TEXT("%.2f s"), Asked);
		Text(FMath::Clamp((bHover ? Mouse : Size.X) - Wide(Now) / 2, Left + 50, Size.X - Right - Wide(Now)), Size.Y - 13, Now, bHover ? Ink : Faint);
		return Layer + 4;
	}

private:
	static FString Parent(const FString& Name)
	{
		int32 Dot;
		return Name.FindLastChar('.', Dot) ? Name.Left(Dot) : FString();
	}
	static FString Group(const FString& Name)
	{
		const FString Of = Parent(Name), Last = Of.IsEmpty() ? Name : Name.Mid(Of.Len() + 1);
		if (Last.Len() == 1) return Of;
		if (Last == TEXT("roll") || Last == TEXT("pitch") || Last == TEXT("yaw")) return Of + TEXT(" angles");
		// Which element of a list it is makes no other kind of number.
		FString Kind;
		int32 Inside = 0;
		for (const TCHAR C : Name)
		{
			Inside -= C == ']';
			if (!Inside) Kind += C;
			Inside += C == '[';
		}
		return Kind;
	}
	TSharedPtr<FView> View;
	float Mouse = -1;
};

/** The numbers of a message, to be clicked for a curve. */
class SNumberList : public SCompoundWidget
{
public:
	SLATE_BEGIN_ARGS(SNumberList) {}
	SLATE_END_ARGS()

	void Construct(const FArguments&, TSharedPtr<FRobosimViews::FView> InView, TWeakPtr<FRobosimEditor> InEditor)
	{
		View = InView, Editor = InEditor;
		ChildSlot
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 4)
			[
				SNew(SEditableTextBox).Style(&TextStyle()).Font(Font(9)).HintText(LOCTEXT("FindNumber", "Search")).Text(FText::FromString(View->Find)).Tag(FName(TEXT("Find_") + View->Topic))
				.OnTextChanged_Lambda([this](const FText& Text) { View->Find = Text.ToString(); Names.Reset(); })
			]
			+ SVerticalBox::Slot().FillHeight(1)
			[
			SAssignNew(List, SListView<TSharedPtr<int32>>).ListItemsSource(&Rows).SelectionMode(ESelectionMode::None)
			.OnGenerateRow_Lambda([this](TSharedPtr<int32> Item, const TSharedRef<STableViewBase>& Table) -> TSharedRef<ITableRow>
			{
				const int32 I = *Item;
				const FString Name = Names[I];
				auto Curve = [V = View, Name] { return V->Curves.FindByPredicate([&](const FRobosimViews::FView::FCurve& C) { return C.Name == Name; }); };
				const FPointerEventHandler Clicked = FPointerEventHandler::CreateLambda([this, Name](const FGeometry&, const FPointerEvent& Event)
				{
					const auto E = Editor.Pin();
					if (!E || Event.GetEffectingButton() != EKeys::LeftMouseButton) return FReply::Unhandled();
					if (const FString Wrong = E->Views().ToggleCurve(*View, Name); !Wrong.IsEmpty()) E->Say(Wrong, true);
					return FReply::Handled();
				});
				return SNew(STableRow<TSharedPtr<int32>>, Table).Style(&RowStyle()).ToolTipText(FText::FromString(Name))
				[
					SNew(SBorder).BorderImage(FCoreStyle::Get().GetBrush("NoBorder")).Padding(FMargin(4, 2)).OnMouseButtonDown(Clicked).OnMouseDoubleClick(Clicked)
					[
						SNew(SHorizontalBox)
						+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 6, 0)
						[
							SNew(SBox).WidthOverride(8).HeightOverride(8)[SNew(SImage).Image(White())
								.ColorAndOpacity_Lambda([Curve] { const auto* C = Curve(); return FSlateColor(C ? SCurvePane::Color(C->Slot) : FLinearColor(0.05f, 0.055f, 0.065f)); })]
						]
						+ SHorizontalBox::Slot().FillWidth(1)
						[
							SNew(STextBlock).Font(Font(9)).Text(FText::FromString(Name.Len() > 46 ? TEXT("...") + Name.Right(44) : Name))
							.ColorAndOpacity_Lambda([Curve] { return FSlateColor(Curve() ? FLinearColor::White : Ink); })
						]
						+ SHorizontalBox::Slot().AutoWidth()
						[
							SNew(STextBlock).Font(FCoreStyle::GetDefaultFontStyle("Mono", 9)).ColorAndOpacity(Ink)
							.Text_Lambda([V = View, I] { return V->Values.IsValidIndex(I) ? FText::FromString(FString::Printf(TEXT("%.5g"), V->Values[I])) : FText(); })
						]
					]
				];
			})
			]
		];
	}
	virtual void Tick(const FGeometry& Geometry, const double Time, const float DeltaSeconds) override
	{
		SCompoundWidget::Tick(Geometry, Time, DeltaSeconds);
		if (Names == View->Names) return;
		Names = View->Names;
		Rows.Reset();
		TArray<FString> Words;
		View->Find.ParseIntoArrayWS(Words);
		for (int32 I = 0; I < Names.Num(); ++I)
			if (!Words.ContainsByPredicate([&](const FString& Word) { return !Names[I].Contains(Word); })) Rows.Add(MakeShared<int32>(I));
		List->RequestListRefresh();
	}

private:
	TSharedPtr<FRobosimViews::FView> View;
	TWeakPtr<FRobosimEditor> Editor;
	TArray<FString> Names;
	TArray<TSharedPtr<int32>> Rows;
	TSharedPtr<SListView<TSharedPtr<int32>>> List;
};

void SRobosimEditor::Construct(const FArguments&, TSharedRef<FRobosimEditor> InEditor)
{
	Editor = InEditor;
	const FMargin Edge(10);
	ChildSlot
	[
		SNew(SOverlay)
		+ SOverlay::Slot()[SNew(SScenePane, InEditor)]
		+ SOverlay::Slot().VAlign(VAlign_Top).HAlign(HAlign_Center).Padding(Edge)[Toolbar()]
		+ SOverlay::Slot().HAlign(HAlign_Center).VAlign(VAlign_Bottom).Padding(FMargin(270, 60, 290, 46))[SAssignNew(Cards, SHorizontalBox)]
		+ SOverlay::Slot().HAlign(HAlign_Left).Padding(FMargin(10, 10, 10, 46))[LibraryPanel()]
		+ SOverlay::Slot().HAlign(HAlign_Right).Padding(FMargin(10, 10, 10, 46))[ScenePanel()]
		+ SOverlay::Slot().VAlign(VAlign_Bottom).Padding(Edge)[StatusLine()]
		+ SOverlay::Slot().HAlign(HAlign_Right).VAlign(VAlign_Bottom).Padding(FMargin(270, 60, 290, 46))[SettingsBox()]
		+ SOverlay::Slot()[DialogBox()]
	];
	Filter(FText());
}

TSharedRef<SWidget> SRobosimEditor::Toolbar()
{
	using EMode = FRobosimEditor::EMode;
	using EDialog = FRobosimEditor::EDialog;
	FRobosimEditor* E = Editor.Pin().Get(); // the editor owns this widget
	auto Slot = [](TSharedRef<SHorizontalBox> Row, TSharedRef<SWidget> Item, float Gap = 4) { Row->AddSlot().AutoWidth().Padding(FMargin(0, 0, Gap, 0))[Item]; };
	TSharedRef<SHorizontalBox> Row = SNew(SHorizontalBox);
	Slot(Row, Button(LOCTEXT("Open", "Open"), LOCTEXT("OpenTip", "Open a world (Ctrl+O)"), [E] { E->Dialog = EDialog::Open; }));
	Slot(Row, Button(LOCTEXT("Save", "Save"), LOCTEXT("SaveTip", "Save the world as SDF (Ctrl+S)"), [E] { E->Dialog = EDialog::Save; }), 14);
	Slot(Row, Button(LOCTEXT("Undo", "Undo"), LOCTEXT("UndoTip", "Ctrl+Z"), [E] { E->Undo(); }, TAttribute<bool>::CreateLambda([E] { return E->CanUndo(); })));
	Slot(Row, Button(LOCTEXT("Redo", "Redo"), LOCTEXT("RedoTip", "Ctrl+Shift+Z"), [E] { E->Redo(); }, TAttribute<bool>::CreateLambda([E] { return E->CanRedo(); })), 14);
	Slot(Row, Button(LOCTEXT("Move", "Move"), LOCTEXT("MoveTip", "Move the selected model (W). Hold Ctrl for steps of 0.25 m."), [E] { E->Mode = EMode::Move; }, true,
		TAttribute<bool>::CreateLambda([E] { return E->Mode == EMode::Move; })));
	Slot(Row, Button(LOCTEXT("Turn", "Turn"), LOCTEXT("TurnTip", "Turn the selected model (E). Hold Ctrl for steps of 15 degrees."), [E] { E->Mode = EMode::Turn; }, true,
		TAttribute<bool>::CreateLambda([E] { return E->Mode == EMode::Turn; })), 14);
	Slot(Row, Button(LOCTEXT("Contacts", "Contacts"), LOCTEXT("ContactsTip", "Where bodies touch, and the forces there (C)"), [E] { E->Insight.bContacts = !E->Insight.bContacts; }, true,
		TAttribute<bool>::CreateLambda([E] { return E->Insight.bContacts; })));
	Slot(Row, Button(LOCTEXT("Frames", "Frames"), LOCTEXT("FramesTip", "Links, joints, sensors and masses of the selected model (G)"), [E] { E->Insight.bFrames = !E->Insight.bFrames; }, true,
		TAttribute<bool>::CreateLambda([E] { return E->Insight.bFrames; })), 14);
	Slot(Row, Button(LOCTEXT("Measure", "Measure"), LOCTEXT("MeasureTip", "Click two points to see how far they are apart (M)"), [E] { E->bMeasuring = !E->bMeasuring, E->Measured.Reset(); }, true,
		TAttribute<bool>::CreateLambda([E] { return E->bMeasuring; })));
	Slot(Row, Button(LOCTEXT("Follow", "Follow"), LOCTEXT("FollowTip", "The camera goes along with the selected model (V). 1, 2 and 3 look from the front, the side and above; P keeps a picture."), [E] { E->ToggleFollow(); }, true,
		TAttribute<bool>::CreateLambda([E] { return !E->Followed.IsEmpty(); })), 14);
	Slot(Row, Button(LOCTEXT("Sound", "Sound"), LOCTEXT("SoundTip", "Propellers, vehicles, wind, rain and thunder, as they are heard where you look from"), [E] { E->ToggleSound(); }, true,
		TAttribute<bool>::CreateLambda([E] { return E->bSound; })));
	Slot(Row, Button(TAttribute<FText>::CreateLambda([E] { const int64 N = E->Collected(); return N < 0 ? LOCTEXT("Collect", "Collect") : FText::Format(LOCTEXT("Collecting", "Collect: {0}"), N); }),
		LOCTEXT("CollectTip", "Keep what the cameras see for training: pictures, masks, depth and boxes (YOLO, COCO)"), [E] { E->ToggleCollect(); }, true,
		TAttribute<bool>::CreateLambda([E] { return E->Collected() >= 0; })), 14);
	Slot(Row, SNew(SBox).WidthOverride(74)[Button(TAttribute<FText>::CreateLambda([E] { return E->World() && E->World()->IsPaused() ? LOCTEXT("Play", "Play") : LOCTEXT("Pause", "Pause"); }),
		LOCTEXT("PlayTip", "Run or stop the time (Space)"), [E] { E->TogglePause(); })]);
	Slot(Row, Button(LOCTEXT("Step", "Step"), LOCTEXT("StepTip", "One physics step"), [E] { E->StepOnce(); },
		TAttribute<bool>::CreateLambda([E] { return E->World() && E->World()->IsPaused(); })));
	Slot(Row, SNew(SBox).WidthOverride(58)[Button(TAttribute<FText>::CreateLambda([E] { return E->Pace == 0 ? LOCTEXT("PaceUsual", "1x") : E->Pace < 0 ? LOCTEXT("PaceMost", "Max") : FText::FromString(FString::Printf(TEXT("%gx"), E->Pace)); }),
		LOCTEXT("PaceTip", "How fast the time goes: a click changes it to 2, 5, as fast as this computer can, 0.1, 0.5 times"), [E] { E->NextPace(); }, true,
		TAttribute<bool>::CreateLambda([E] { return E->Pace != 0; }))], 0);
	return SNew(SBorder).BorderImage(Panel()).Padding(6)[Row];
}

TSharedRef<SWidget> SRobosimEditor::TopicList()
{
	using FTopic = TSharedPtr<FRobosimViews::FTopic>;
	return SAssignNew(TopicRows, SListView<FTopic>).ListItemsSource(&Topics).SelectionMode(ESelectionMode::None)
		.OnGenerateRow_Lambda([this](FTopic Item, const TSharedRef<STableViewBase>& Table) -> TSharedRef<ITableRow>
		{
			FString Short = Item->Type;
			Short.RemoveFromStart(TEXT("gz.msgs."));
			// A list without selection reports no clicks, so the row's content takes them.
			const FPointerEventHandler Clicked = FPointerEventHandler::CreateLambda([this, Name = Item->Name](const FGeometry&, const FPointerEvent& Event)
			{
				if (Event.GetEffectingButton() != EKeys::LeftMouseButton) return FReply::Unhandled();
				if (const auto E = Editor.Pin()) E->ToggleView(Name);
				return FReply::Handled();
			});
			return SNew(STableRow<FTopic>, Table).Style(&RowStyle()).ToolTipText(FText::FromString(Item->Name))
			[
				SNew(SBorder).BorderImage(FCoreStyle::Get().GetBrush("NoBorder")).Padding(FMargin(8, 3)).OnMouseButtonDown(Clicked).OnMouseDoubleClick(Clicked)
				[
					SNew(SVerticalBox)
					+ SVerticalBox::Slot().AutoHeight()
					[
						// The end of a long name says more than its start.
						SNew(STextBlock).Font(Font(9, true)).Text(FText::FromString(Item->Name.Len() > 33 ? TEXT("...") + Item->Name.Right(31) : Item->Name))
						.ColorAndOpacity_Lambda([this, Name = Item->Name] { const auto E = Editor.Pin(); return FSlateColor(E && E->Views().IsOpen(Name) ? Accent : Ink); })
					]
					+ SVerticalBox::Slot().AutoHeight()[Label(FText::FromString(Short), 8, false, Faint)]
				]
			];
		});
}

/** One open view: its picture or its text, and how often it comes. */
TSharedRef<SWidget> SRobosimEditor::Card(TSharedPtr<FRobosimViews::FView> View)
{
	auto Numbers = [View] { return View->Kind == RS_VIEW_TEXT && View->bNumbers; };
	auto Plain = [View, Numbers] { return View->Kind != RS_VIEW_IMAGE && !Numbers(); };
	auto When = [](TFunction<bool()> Is) { return TAttribute<EVisibility>::CreateLambda([Is] { return Is() ? EVisibility::Visible : EVisibility::Collapsed; }); };
	return SNew(SBox).WidthOverride_Lambda([Numbers] { return FOptionalSize(Numbers() ? 460 : 330); })
		.HeightOverride_Lambda([Numbers, View] { return FOptionalSize(Numbers() && View->Curves.Num() ? 470 : 280); })
	[
		SNew(SBorder).BorderImage(Panel()).Padding(8)
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 6)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)
				[SNew(STextBlock).Text(FText::FromString(View->Topic.Len() > (View->Camera.IsEmpty() ? 38 : 20) ? TEXT("...") + View->Topic.Right(View->Camera.IsEmpty() ? 36 : 18) : View->Topic)).Font(Font(9, true)).ColorAndOpacity(FLinearColor::White)]
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(6, 0)
				[SNew(STextBlock).Font(Font(9)).ColorAndOpacity(Accent).Text_Lambda([View] { return FText::FromString(FString::Printf(TEXT("%.1f Hz"), View->Rate)); })]
				+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 4, 0)
				[
					SNew(SBox).Visibility(When([Numbers, View] { return Numbers() && View->Curves.Num(); }))
					[Button(LOCTEXT("Csv", "CSV"), LOCTEXT("CsvTip", "Save the curves as a table"), [this, View] { if (const auto E = Editor.Pin()) E->SaveCurves(View->Topic); })]
				]
				+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 4, 0)
				[
					SNew(SBox).Visibility(When([View] { return View->Kind == RS_VIEW_TEXT && View->Names.Num(); }))
					[Button(LOCTEXT("Plot", "Plot"), LOCTEXT("PlotTip", "Its numbers, and curves of them"), [View] { View->bNumbers = !View->bNumbers; }, true,
						TAttribute<bool>::CreateLambda([View] { return View->bNumbers; }))]
				]
				+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 4, 0)
				[
					SNew(SBox).Tag("Record").Visibility(When([View] { return !View->Camera.IsEmpty(); }))
					[Button(TAttribute<FText>::CreateLambda([View] { return View->Recording.IsEmpty() ? LOCTEXT("Record", "Rec") : LOCTEXT("RecordStop", "Stop"); }), LOCTEXT("RecordTip", "Records what this camera sees, in ~/robosim/videos"),
						[this, View] { if (const auto E = Editor.Pin()) E->ToggleRecording(*View); }, true, TAttribute<bool>::CreateLambda([View] { return !View->Recording.IsEmpty(); }))]
				]
				+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 4, 0)
				[
					SNew(SBox).Visibility(When([View] { return !View->Camera.IsEmpty(); }))
					[Button(LOCTEXT("Live", "Live"), LOCTEXT("LiveTip", "Where players such as VLC, QGroundControl or a browser find this camera: H.264, H.265, Motion JPEG or raw"),
						[this, View] { if (const auto E = Editor.Pin()) E->ShowAddress(*View); })]
				]
				+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 4, 0)
				[
					SNew(SBox).Visibility(When([View] { return !View->Camera.IsEmpty(); }))
					[Button(LOCTEXT("Lens", "Lens"), LOCTEXT("LensTip", "Angle, distortion, focus, exposure, dirt and scratches"), [this, View]
						{
							const auto E = Editor.Pin();
							FString Model, Sensor;
							if (!E || !View->Camera.Split(TEXT("/"), &Model, &Sensor)) return;
							FindSettingBox->SetText(FText::FromString(TEXT("Now: camera")));
							E->OpenSettings(Model);
						})]
				]
				+ SHorizontalBox::Slot().AutoWidth()[Button(LOCTEXT("CloseView", "x"), LOCTEXT("CloseViewTip", "Close"), [this, View] { if (const auto E = Editor.Pin()) E->ToggleView(View->Topic); })]
			]
			+ SVerticalBox::Slot().FillHeight(1)
			[
				SNew(SOverlay)
				+ SOverlay::Slot()
				[SNew(SScaleBox).Stretch(EStretch::ScaleToFit).Visibility_Lambda([View] { return View->Kind == RS_VIEW_IMAGE ? EVisibility::SelfHitTestInvisible : EVisibility::Collapsed; })[SNew(SImage).Image(&View->Brush)]]
				+ SOverlay::Slot()
				[
					SNew(SVerticalBox).Visibility(When(Numbers))
					+ SVerticalBox::Slot().FillHeight(1.6f).Padding(0, 0, 0, 6)
					[SNew(SBox).Visibility(When([View] { return View->Curves.Num() > 0; }))[SNew(SCurvePane, View)]]
					+ SVerticalBox::Slot().FillHeight(1)[SNew(SNumberList, View, Editor)]
				]
				+ SOverlay::Slot()
				[
					SNew(SScrollBox).Visibility(When(Plain))
					+ SScrollBox::Slot()
					[
						SNew(STextBlock).Font(FCoreStyle::GetDefaultFontStyle("Mono", 8)).ColorAndOpacity(Ink)
						.Text_Lambda([View] { return View->Kind == RS_VIEW_NOTHING ? LOCTEXT("Waiting", "No message yet") : FText::FromString(View->Text); })
					]
				]
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 5, 0, 0)
			[
				SNew(STextBlock).Font(Font(8)).ColorAndOpacity(Faint).OverflowPolicy(ETextOverflowPolicy::Ellipsis)
				.Text_Lambda([View] { return FText::FromString(View->Kind == RS_VIEW_IMAGE ? View->Text : View->Kind == RS_VIEW_POINTS ? TEXT("The points are drawn in the scene")
					: View->bNumbers ? TEXT("Click a number for its curve; the wheel changes the time") : View->Type); })
			]
		]
	];
}

TSharedRef<SWidget> SRobosimEditor::LibraryPanel()
{
	FRobosimEditor* E = Editor.Pin().Get(); // the editor owns this widget
	return SNew(SBox).WidthOverride(250)
	[
		SNew(SBorder).BorderImage(Panel()).Padding(10)
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().FillWidth(1).Padding(0, 0, 4, 0)[Button(LOCTEXT("Library", "Library"), LOCTEXT("LibraryTip", "Models to add"), [E] { E->bTopics = false; }, true,
					TAttribute<bool>::CreateLambda([E] { return !E->bTopics; }))]
				+ SHorizontalBox::Slot().FillWidth(1)[Button(LOCTEXT("Topics", "Topics"), LOCTEXT("TopicsTip", "What the sensors and programs publish (T)"), [E] { E->bTopics = true; }, true,
					TAttribute<bool>::CreateLambda([E] { return E->bTopics; }))]
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 8)
			[
				SNew(STextBlock).Font(Font(9)).ColorAndOpacity(Faint)
				.Text_Lambda([E] { return E->bTopics ? LOCTEXT("TopicsHint", "Click one to see it, again to close it") : LOCTEXT("LibraryHint", "Drag a model into the scene"); })
			]
			+ SVerticalBox::Slot().FillHeight(1)[SNew(SBox).Visibility_Lambda([E] { return E->bTopics ? EVisibility::Visible : EVisibility::Collapsed; })[TopicList()]]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
			[
				SNew(SEditableTextBox).Visibility_Lambda([E] { return E->bTopics ? EVisibility::Collapsed : EVisibility::Visible; }).Style(&TextStyle()).HintText(LOCTEXT("Search", "Search")).Tag("Search")
				.OnTextChanged(this, &SRobosimEditor::Filter)
			]
			+ SVerticalBox::Slot().FillHeight(1)
			[
				SAssignNew(AssetList, SListView<FAsset>).Visibility_Lambda([E] { return E->bTopics ? EVisibility::Collapsed : EVisibility::Visible; }).ListItemsSource(&Shown).SelectionMode(ESelectionMode::Single)
				.OnGenerateRow_Lambda([this](FAsset Item, const TSharedRef<STableViewBase>& Table) -> TSharedRef<ITableRow>
				{
					if (Item->Source.IsEmpty()) // a heading
						return SNew(STableRow<FAsset>, Table).Style(&RowStyle()).ShowSelection(false).Padding(FMargin(2, 8, 2, 3))
							[Label(FText::FromString(Item->Group), 9, true, Faint)];
					return SNew(STableRow<FAsset>, Table).Style(&RowStyle()).Padding(FMargin(8, 4))
						.OnDragDetected_Lambda([Item](const FGeometry&, const FPointerEvent&) { return FReply::Handled().BeginDragDrop(FAssetDrag::New(Item)); })
						[Label(FText::FromString(Item->Name))];
				})
				.OnMouseButtonDoubleClick_Lambda([this](FAsset Item)
				{
					if (const auto E = Editor.Pin(); E && !Item->Source.IsEmpty()) E->AddInView(*Item);
				})
			]
		]
	];
}

void SRobosimEditor::Filter(const FText& Text)
{
	const FString Wanted = Text.ToString().TrimStartAndEnd();
	Shown.Reset();
	FString Group;
	for (const FAsset& Item : Editor.Pin()->Library())
	{
		if (!Wanted.IsEmpty() && !Item->Name.Contains(Wanted)) continue;
		if (Item->Group != Group)
		{
			Group = Item->Group;
			Shown.Add(MakeShared<FRobosimEditor::FAsset>(FRobosimEditor::FAsset{FString(), Group, FString()}));
		}
		Shown.Add(Item);
	}
	AssetList->RequestListRefresh();
}

TSharedRef<SWidget> SRobosimEditor::ScenePanel()
{
	return SNew(SBox).WidthOverride(270)
	[
		SNew(SBorder).BorderImage(Panel()).Padding(10)
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().FillWidth(1)[Label(LOCTEXT("Scene", "Scene"), 12, true)]
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
				[
					SNew(STextBlock).Font(Font(9)).ColorAndOpacity(Faint)
					.Text_Lambda([this] { return FText::Format(LOCTEXT("Count", "{0} models"), Models.Num()); })
				]
			]
			+ SVerticalBox::Slot().FillHeight(1)
			[
				SAssignNew(ModelList, SListView<FName_>).ListItemsSource(&Models).SelectionMode(ESelectionMode::Multi)
				.OnGenerateRow_Lambda([](FName_ Item, const TSharedRef<STableViewBase>& Table) -> TSharedRef<ITableRow>
				{
					return SNew(STableRow<FName_>, Table).Style(&RowStyle()).Padding(FMargin(8, 4))[Label(FText::FromString(*Item))];
				})
				.OnSelectionChanged_Lambda([this](FName_ Item, ESelectInfo::Type How)
				{
					const auto E = Editor.Pin();
					if (!E || How == ESelectInfo::Direct) return;
					E->Select(FString());
					for (const FName_& One : ModelList->GetSelectedItems())
						if (One != Item) E->Select(*One, true);
					if (Item && ModelList->IsItemSelected(Item)) E->Select(*Item, true); // the handles go to the last one
					LastSelected = E->Selection();
				})
				.OnMouseButtonDoubleClick_Lambda([this](FName_) { if (const auto E = Editor.Pin()) E->Focus(); })
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 10, 0, 0)[Details()]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)[HandsCard()]
			+ SVerticalBox::Slot().AutoHeight()[SunCard()]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)[WeatherCard()]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)[WindCard()]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)[TemperatureCard()]
		]
	];
}

TSharedRef<SWidget> SRobosimEditor::Number(const FText& Name, int32 Index, const FLinearColor& Color)
{
	return SNew(SHorizontalBox)
		+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 5, 0)[SNew(SBox).WidthOverride(12)[Label(Name, 9, true, Color)]]
		+ SHorizontalBox::Slot().FillWidth(1)
		[
			SNew(SEditableTextBox).Style(&TextStyle()).Font(Font(9)).Tag(FName(*FString::Printf(TEXT("Value%d"), Index)))
			.SelectAllTextWhenFocused(true)
			.Text_Lambda([this, Index] { return bHasValues ? FText::FromString(FString::Printf(TEXT("%.*f"), Index < 3 ? 3 : 2, Values[Index])) : FText(); })
			.OnKeyCharHandler_Lambda([this, Index](const FGeometry&, const FCharacterEvent& Event)
			{
				if (Event.GetCharacter() >= ' ' || Event.GetCharacter() == '\b') Typed = Index;
				return FReply::Unhandled();
			})
			.OnTextCommitted_Lambda([this, Index](const FText& Text, ETextCommit::Type How)
			{
				// Leaving a field commits again, with a text that may be old by then.
				const auto E = Editor.Pin();
				const bool bTyped = Typed == Index;
				Typed = -1;
				double Value = 0;
				if (!E || !bTyped || !bHasValues || How == ETextCommit::OnCleared) return;
				if (!LexTryParseString(Value, *Text.ToString().TrimStartAndEnd().Replace(TEXT(","), TEXT("."))))
				{
					E->Say(TEXT("Not a number: ") + Text.ToString(), true);
					return;
				}
				double V[6];
				FMemory::Memcpy(V, Values, sizeof V);
				V[Index] = Value;
				// Fixed axes: roll about x, then pitch about y, then yaw about z.
				const FQuat Q = FQuat(FVector::ZAxisVector, FMath::DegreesToRadians(V[5])) * FQuat(FVector::YAxisVector, FMath::DegreesToRadians(V[4])) *
					FQuat(FVector::XAxisVector, FMath::DegreesToRadians(V[3]));
				E->MoveTo(RobosimFrames::Pose(rs_pose{{V[0], V[1], V[2]}, {Q.W, Q.X, Q.Y, Q.Z}}));
			})
		];
}

TSharedRef<SWidget> SRobosimEditor::Details()
{
	FRobosimEditor* E = Editor.Pin().Get();
	auto Three = [this](const FText& Title, const FText& A, const FText& B, const FText& C, int32 First)
	{
		return SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 4)[Label(Title, 9, false, Faint)]
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().FillWidth(1).Padding(0, 0, 6, 0)[Number(A, First, Red)]
				+ SHorizontalBox::Slot().FillWidth(1).Padding(0, 0, 6, 0)[Number(B, First + 1, Green)]
				+ SHorizontalBox::Slot().FillWidth(1)[Number(C, First + 2, Blue)]
			];
	};
	auto Change = [E](double Scale, const FLinearColor* Color, double Brightness, const TCHAR* Label)
	{
		rs_change C{Scale, Color != nullptr, {}, Brightness};
		if (Color) C.color[0] = Color->R, C.color[1] = Color->G, C.color[2] = Color->B;
		E->Change(C, Label);
	};
	const TSharedRef<SHorizontalBox> Sizes = SNew(SHorizontalBox);
	int32 Index = 0;
	for (const double Factor : {0.5, 0.9, 1.1, 2.0})
		Sizes->AddSlot().FillWidth(1).Padding(0, 0, 4, 0)[Button(FText::FromString(FString::SanitizeFloat(Factor)), LOCTEXT("SizeTip", "Makes it so many times as large"),
			[Change, Factor] { Change(Factor, nullptr, 1, TEXT("Resized")); })];
	Sizes->AddSlot().FillWidth(1)
	[
		SNew(SEditableTextBox).Style(&TextStyle()).Font(Font(9)).Tag("Scale").HintText(LOCTEXT("Times", "x")).SelectAllTextWhenFocused(true)
		.OnTextCommitted_Lambda([E, Change](const FText& Text, ETextCommit::Type How)
		{
			double Value = 0;
			if (How != ETextCommit::OnEnter || Text.IsEmpty()) return;
			if (LexTryParseString(Value, *Text.ToString().TrimStartAndEnd().Replace(TEXT(","), TEXT("."))) && Value > 0) Change(Value, nullptr, 1, TEXT("Resized"));
			else E->Say(TEXT("Not a size: ") + Text.ToString(), true);
		})
	];
	const TSharedRef<SHorizontalBox> Colors = SNew(SHorizontalBox);
	for (const FLinearColor Color : {FLinearColor(0.8f, 0.8f, 0.8f), FLinearColor(0.2f, 0.2f, 0.2f), FLinearColor(0.02f, 0.02f, 0.02f), FLinearColor(0.7f, 0.03f, 0.02f),
		FLinearColor(0.8f, 0.25f, 0.01f), FLinearColor(0.8f, 0.6f, 0.02f), FLinearColor(0.04f, 0.35f, 0.06f), FLinearColor(0.02f, 0.1f, 0.6f)})
	{
		Colors->AddSlot().FillWidth(1).Padding(0, 0, 4, 0)
		[
			SNew(SBorder).BorderImage(White()).BorderBackgroundColor(Color).Padding(FMargin(0, 9)).Tag(FName(*FString::Printf(TEXT("Color%d"), Index++)))
			.ToolTipText(LOCTEXT("ColorTip", "Paints it; a lamp shines in this colour"))
			.OnMouseButtonDown_Lambda([Change, Color](const FGeometry&, const FPointerEvent&) { Change(1, &Color, 1, TEXT("Painted")); return FReply::Handled(); })
		];
	}
	return SNew(SBorder).BorderImage(CardBrush()).Padding(10)
		.Visibility_Lambda([this] { return bHasValues ? EVisibility::Visible : EVisibility::Collapsed; })
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight()[SNew(STextBlock).Font(Font(11, true)).ColorAndOpacity(FLinearColor::White).OverflowPolicy(ETextOverflowPolicy::Ellipsis)
				.Text_Lambda([E] { return FText::FromString(E->Others.Num() ? FString::Printf(TEXT("%s and %d more"), *E->Selected, E->Others.Num()) : E->Selected); })]
			+ SVerticalBox::Slot().AutoHeight()[Three(LOCTEXT("Position", "Position, m"), LOCTEXT("X", "X"), LOCTEXT("Y", "Y"), LOCTEXT("Z", "Z"), 0)]
			+ SVerticalBox::Slot().AutoHeight()[Three(LOCTEXT("Rotation", "Roll, pitch, yaw, degrees"), LOCTEXT("R", "R"), LOCTEXT("P", "P"), LOCTEXT("Yaw", "Y"), 3)]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 4)[Label(LOCTEXT("Size", "Size, times"), 9, false, Faint)]
			+ SVerticalBox::Slot().AutoHeight()[Sizes]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 4)[Label(LOCTEXT("Color", "Colour"), 9, false, Faint)]
			+ SVerticalBox::Slot().AutoHeight()[Colors]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)
			[
				SNew(SHorizontalBox).Visibility_Lambda([E] { return E->HasLamps() ? EVisibility::Visible : EVisibility::Collapsed; })
				+ SHorizontalBox::Slot().FillWidth(1).Padding(0, 0, 4, 0)[Button(LOCTEXT("Dimmer", "Dimmer"), LOCTEXT("DimmerTip", "Half the light"), [Change] { Change(1, nullptr, 0.5, TEXT("Dimmed")); })]
				+ SHorizontalBox::Slot().FillWidth(1)[Button(LOCTEXT("Brighter", "Brighter"), LOCTEXT("BrighterTip", "Twice the light"), [Change] { Change(1, nullptr, 2, TEXT("Brightened")); })]
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 12, 0, 0)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().FillWidth(1).Padding(0, 0, 4, 0)[Button(LOCTEXT("Focus", "Focus"), LOCTEXT("FocusTip", "Bring it into view (F)"), [E] { E->Focus(); })]
				+ SHorizontalBox::Slot().FillWidth(1).Padding(0, 0, 4, 0)[Button(LOCTEXT("Copy", "Copy"), LOCTEXT("CopyTip", "Put a copy next to it (Ctrl+D)"), [E] { E->Duplicate(); })]
				+ SHorizontalBox::Slot().FillWidth(1)[Button(LOCTEXT("Delete", "Delete"), LOCTEXT("DeleteTip", "Remove it (Delete)"), [E] { E->Remove(); })]
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 4, 0, 0)
			[
				SNew(SHorizontalBox).Visibility_Lambda([E] { return E->CanDrive() ? EVisibility::Visible : EVisibility::Collapsed; })
				+ SHorizontalBox::Slot().FillWidth(1).Padding(0, 0, 4, 0)[Button(LOCTEXT("Route", "Route"), LOCTEXT("RouteTip", "Click where it shall drive by itself (R)"),
					[E] { E->DrawRoute(); }, true, TAttribute<bool>::CreateLambda([E] { return !E->Routing.IsEmpty(); }))]
				+ SHorizontalBox::Slot().FillWidth(1)[Button(LOCTEXT("RouteStop", "Stop"), LOCTEXT("RouteStopTip", "It does not drive by itself any more"), [E] { E->StopRoute(); })]
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 4, 0, 0)
			[Button(LOCTEXT("Settings", "Settings"), LOCTEXT("SettingsTip", "Masses, friction, joints, sensors and plugins"),
				[E] { E->SettingsOf.IsEmpty() ? E->OpenSettings() : E->CloseSettings(); }, true, TAttribute<bool>::CreateLambda([E] { return !E->SettingsOf.IsEmpty(); }))]
		];
}

/** The settings of the selected model, all in one list. */
TSharedRef<SWidget> SRobosimEditor::SettingsBox()
{
	FRobosimEditor* E = Editor.Pin().Get();
	auto Changes = [E] { int32 N = 0; for (const FSetting& S : E->Settings) N += S->Changed(); return N; };
	return SNew(SBox).WidthOverride(560).HeightOverride(620)
		.Visibility_Lambda([E] { return E->SettingsOf.IsEmpty() ? EVisibility::Collapsed : EVisibility::Visible; })
		[
			SNew(SBorder).BorderImage(Panel()).Padding(12)
			[
				SNew(SVerticalBox)
				+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)
					[SNew(STextBlock).Font(Font(12, true)).ColorAndOpacity(FLinearColor::White).Text_Lambda([E] { return FText::FromString(TEXT("Settings of ") + E->SettingsOf); })]
					+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 4, 0)
					[
						SNew(SBox).Tag("ApplySettings")
						[Button(TAttribute<FText>::CreateLambda([Changes] { const int32 N = Changes(); return N ? FText::Format(LOCTEXT("ApplyN", "Apply {0}"), N) : LOCTEXT("Apply", "Apply"); }),
							LOCTEXT("ApplyTip", "Those that say \"Now\" count at once. For the others the model is made anew where it is; its joints start over."), [E] { E->ApplySettings(); },
							TAttribute<bool>::CreateLambda([Changes] { return Changes() > 0; }), TAttribute<bool>::CreateLambda([Changes] { return Changes() > 0; }))]
					]
					+ SHorizontalBox::Slot().AutoWidth()[Button(LOCTEXT("CloseSettings", "x"), LOCTEXT("CloseSettingsTip", "Close without changes (Escape)"), [E] { E->CloseSettings(); })]
				]
				+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 6)
				[
					SAssignNew(FindSettingBox, SEditableTextBox).Style(&TextStyle()).Tag("FindSetting").HintText(LOCTEXT("FindSetting", "Search, such as: imu noise"))
					.OnTextChanged_Lambda([this](const FText& Text) { WantedSettings = Text.ToString(); ListSettings(); })
				]
				+ SVerticalBox::Slot().FillHeight(1)
				[
					SAssignNew(SettingRows, SListView<FSetting>).ListItemsSource(&ShownSettings).SelectionMode(ESelectionMode::None)
					.OnGenerateRow_Lambda([](FSetting Item, const TSharedRef<STableViewBase>& Table) -> TSharedRef<ITableRow>
					{
						if (Item->Path.IsEmpty())
							return SNew(STableRow<FSetting>, Table).Style(&RowStyle()).Padding(FMargin(2, 8, 2, 3))[Label(FText::FromString(Item->Group), 9, true, Faint)];
						FString About = Item->Group + TEXT(": ") + Item->Name;
						if (!Item->About.IsEmpty()) About += TEXT("\n\n") + Item->About;
						// Yes or no is a click, all else is typed.
						const bool bSwitch = Item->Value == TEXT("true") || Item->Value == TEXT("false");
						const TSharedRef<SWidget> Field = bSwitch
							? StaticCastSharedRef<SWidget>(SNew(SBox).Tag(FName(Item->Group + TEXT("|") + Item->Name))
								[Button(TAttribute<FText>::CreateLambda([Item] { return Item->New == TEXT("true") ? LOCTEXT("Yes", "yes") : LOCTEXT("No", "no"); }), FText(),
									[Item] { Item->New = Item->New == TEXT("true") ? TEXT("false") : TEXT("true"); }, true, TAttribute<bool>::CreateLambda([Item] { return Item->Changed(); }))])
							: StaticCastSharedRef<SWidget>(SNew(SEditableTextBox).Style(&TextStyle()).Font(Font(9)).SelectAllTextWhenFocused(true).Tag(FName(Item->Group + TEXT("|") + Item->Name))
								.Text(FText::FromString(Item->New))
								.OnTextChanged_Lambda([Item](const FText& Text) { Item->New = Text.ToString().TrimStartAndEnd(); }));
						return SNew(STableRow<FSetting>, Table).Style(&RowStyle()).Padding(FMargin(8, 2)).ToolTipText(FText::FromString(About))
							[
								SNew(SHorizontalBox)
								+ SHorizontalBox::Slot().FillWidth(1.2f).VAlign(VAlign_Center).Padding(0, 0, 8, 0)
								[
									SNew(STextBlock).Font(Font(9)).Text(FText::FromString(Item->Name)).OverflowPolicy(ETextOverflowPolicy::Ellipsis)
									.ColorAndOpacity_Lambda([Item] { return FSlateColor(Item->Changed() ? Accent : Ink); })
								]
								+ SHorizontalBox::Slot().FillWidth(1)[Field]
							];
					})
				]
				+ SVerticalBox::Slot().AutoHeight().Padding(0, 6, 0, 0)
				[Label(LOCTEXT("SettingsHint", "The inertia goes along with a mass. Hold the mouse over a name for what it means."), 8, false, Faint)]
			]
		];
}

void SRobosimEditor::ListSettings()
{
	TArray<FString> Words;
	WantedSettings.ParseIntoArrayWS(Words);
	ShownSettings.Reset();
	FString Group;
	for (const FSetting& S : LastSettings)
	{
		if (Words.ContainsByPredicate([&](const FString& Word) { return !S->Name.Contains(Word) && !S->Group.Contains(Word); })) continue;
		if (S->Group != Group)
		{
			Group = S->Group;
			ShownSettings.Add(MakeShared<FRobosimEditor::FSetting>());
			ShownSettings.Last()->Group = Group;
		}
		ShownSettings.Add(S);
	}
	SettingRows->RequestListRefresh();
}

/** Driving and joints of the selected robot. */
TSharedRef<SWidget> SRobosimEditor::HandsCard()
{
	FRobosimEditor* E = Editor.Pin().Get();
	auto When = [](TFunction<bool()> Is) { return TAttribute<EVisibility>::CreateLambda([Is] { return Is() ? EVisibility::Visible : EVisibility::Collapsed; }); };
	return SNew(SBorder).BorderImage(CardBrush()).Padding(10)
		.Visibility(When([this, E] { return bHasValues && (E->Hands.Kind() != RS_DRIVE_NONE || E->Hands.Joints().Num()); }))
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(SVerticalBox).Visibility(When([E] { return E->Hands.Kind() != RS_DRIVE_NONE; }))
				+ SVerticalBox::Slot().AutoHeight()[Label(LOCTEXT("Drive", "Drive with the arrow keys"), 11, true, FLinearColor::White)]
				+ SVerticalBox::Slot().AutoHeight().Padding(0, 4, 0, 0)
				[
					SNew(STextBlock).Font(Font(9)).ColorAndOpacity(Faint).Text(LOCTEXT("DriveAir", "Page up and down: height. Shift: sideways"))
					.Visibility(When([E] { return E->Hands.Kind() == RS_DRIVE_AIR; }))
				]
				+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 2)
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().FillWidth(1)[Label(LOCTEXT("DriveSpeed", "Speed, m/s"), 9, false, Faint)]
					+ SHorizontalBox::Slot().AutoWidth()[SNew(STextBlock).Font(Font(9)).ColorAndOpacity(Ink).Text_Lambda([E] { return FText::FromString(FString::Printf(TEXT("%.1f"), E->Hands.Speed)); })]
				]
				+ SVerticalBox::Slot().AutoHeight()
				[
					SNew(SSlider).Tag("DriveSpeed").MinValue(0.1f).MaxValue(5).IndentHandle(false).SliderBarColor(Faint).SliderHandleColor(Accent).IsFocusable(false)
					.Value_Lambda([E] { return float(E->Hands.Speed); }).OnValueChanged_Lambda([E](float Value) { E->Hands.Speed = Value; })
				]
			]
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(SHorizontalBox).Visibility(When([E] { return E->Hands.Joints().Num() > 0; }))
				+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)[Label(LOCTEXT("Joints", "Joints"), 11, true, FLinearColor::White)]
				+ SHorizontalBox::Slot().AutoWidth()[Button(LOCTEXT("Free", "Free"), LOCTEXT("FreeTip", "Holds none of the joints any more"),
					[E] { if (E->World()) E->Hands.Free(*E->World()); },
					TAttribute<bool>::CreateLambda([E] { return E->Hands.Joints().ContainsByPredicate([](const rs_joint& J) { return J.held != 0; }); }))]
			]
			+ SVerticalBox::Slot().AutoHeight().MaxHeight(170)
			[
				SNew(SScrollBox).Visibility(When([E] { return E->Hands.Joints().Num() > 0; }))
				+ SScrollBox::Slot()[SAssignNew(JointRows, SVerticalBox)]
			]
		];
}

/** Where the sun stands, while no model is selected. */
TSharedRef<SWidget> SRobosimEditor::SunCard()
{
	FRobosimEditor* E = Editor.Pin().Get();
	auto Slider = [this, E](const FText& Name, const TCHAR* Tag, int32 K, double Low, double High)
	{
		return SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 2)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().FillWidth(1)[Label(Name, 9, false, Faint)]
				+ SHorizontalBox::Slot().AutoWidth()[SNew(STextBlock).Font(Font(9)).ColorAndOpacity(Ink).Text_Lambda([this, K] { return FText::FromString(FString::Printf(TEXT("%.0f"), Sun[K])); })]
			]
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(SSlider).Tag(Tag).MinValue(Low).MaxValue(High).IndentHandle(false).SliderBarColor(Faint).SliderHandleColor(Accent).IsFocusable(false)
				.Value_Lambda([this, K] { return float(Sun[K]); })
				.OnMouseCaptureBegin_Lambda([this] { bSunHeld = true; SunBefore[0] = Sun[0], SunBefore[1] = Sun[1]; })
				.OnValueChanged_Lambda([this, E, K](float Value) { Sun[K] = Value; E->TurnSun(Sun[0], Sun[1]); })
				.OnMouseCaptureEnd_Lambda([this, E] { bSunHeld = false; E->SunTurned(SunBefore[0], SunBefore[1], Sun[0], Sun[1]); })
			];
	};
	return SNew(SBorder).BorderImage(CardBrush()).Padding(10)
		.Visibility_Lambda([this] { return !bHasValues && bHasSun ? EVisibility::Visible : EVisibility::Collapsed; })
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight()[Label(LOCTEXT("Sun", "Sun"), 11, true, FLinearColor::White)]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("SunHeight", "Height, degrees"), TEXT("SunHeight"), 0, -10, 90)]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("SunDirection", "Direction, degrees from X to Y"), TEXT("SunDirection"), 1, -180, 180)]
		];
}

/** Fog, rain, clouds, wet ground and snow, below the sun. */
TSharedRef<SWidget> SRobosimEditor::WeatherCard()
{
	FRobosimEditor* E = Editor.Pin().Get();
	auto Slider = [this, E](const FText& Name, const TCHAR* Tag, int32 K)
	{
		return SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 2)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().FillWidth(1)[Label(Name, 9, false, Faint)]
				+ SHorizontalBox::Slot().AutoWidth()[SNew(STextBlock).Font(Font(9)).ColorAndOpacity(Ink).Text_Lambda([this, K] { return WeatherText(ToWeather(Sky), K); })]
			]
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(SSlider).Tag(Tag).IndentHandle(false).SliderBarColor(Faint).SliderHandleColor(Accent).IsFocusable(false)
				.Value_Lambda([this, K] { return float(Sky[K]); })
				.OnMouseCaptureBegin_Lambda([this] { bSkyHeld = true; FMemory::Memcpy(SkyBefore, Sky); })
				.OnValueChanged_Lambda([this, E, K](float Value)
				{
					// Rain makes the ground wet at once, and snow white.
					if (K == 1 && Value > 0 && Sky[1] == 0) Sky[3] = 1;
					if (K == 4 && Value > 0 && Sky[4] == 0) Sky[5] = 1;
					Sky[K] = Value;
					E->ChangeWeather(ToWeather(Sky));
				})
				.OnMouseCaptureEnd_Lambda([this, E] { bSkyHeld = false; E->WeatherChanged(ToWeather(SkyBefore), ToWeather(Sky)); })
			];
	};
	return SNew(SBorder).BorderImage(CardBrush()).Padding(10)
		.Visibility_Lambda([this] { return !bHasValues && Tab == EPart::Weather ? EVisibility::Visible : EVisibility::Collapsed; })
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight()[EnvironmentTabs()]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)[SAssignNew(SkyButtons, SUniformGridPanel).SlotPadding(FMargin(1))]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("Fog", "Fog"), TEXT("Fog"), 0)]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("Rain", "Rain"), TEXT("Rain"), 1)]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("Clouds", "Clouds"), TEXT("Clouds"), 2)]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("Wet", "Wet ground"), TEXT("Wet"), 3)]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("Snow", "Snow"), TEXT("Snow"), 4)]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("SnowCover", "Snow on the ground"), TEXT("SnowCover"), 5)]
		];
}

/** The wind, in the place of the weather. */
TSharedRef<SWidget> SRobosimEditor::WindCard()
{
	FRobosimEditor* E = Editor.Pin().Get();
	struct FKind { double rs_wind::*Value; double Most; bool bFine; const TCHAR* Format; }; // bFine: small values get more room
	auto Slider = [this, E](const FText& Name, const TCHAR* Tag, FKind K)
	{
		return SNew(SVerticalBox)
			// The recording tells speed and direction.
			.IsEnabled_Lambda([this, K] { return !Air.record[0] || (K.Value != &rs_wind::speed && K.Value != &rs_wind::direction); })
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 2)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().FillWidth(1)[Label(Name, 9, false, Faint)]
				+ SHorizontalBox::Slot().AutoWidth()[SNew(STextBlock).Font(Font(9)).ColorAndOpacity(Ink).Text_Lambda([this, K] { return FText::FromString(FString::Printf(TEXT("%.1f %s"), Air.*K.Value, K.Format)); })]
			]
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(SSlider).Tag(Tag).IndentHandle(false).SliderBarColor(Faint).SliderHandleColor(Accent).IsFocusable(false)
				.Value_Lambda([this, K] { const double Part = FMath::Clamp(Air.*K.Value / K.Most, 0., 1.); return float(K.bFine ? FMath::Sqrt(Part) : Part); })
				.OnMouseCaptureBegin_Lambda([this] { bAirHeld = true; AirBefore = Air; })
				.OnValueChanged_Lambda([this, E, K](float Value) { Air.*K.Value = K.Most * (K.bFine ? Value * Value : Value); E->ChangeWind(Air); })
				.OnMouseCaptureEnd_Lambda([this, E] { bAirHeld = false; E->WindChanged(AirBefore, Air); })
			];
	};
	return SNew(SBorder).BorderImage(CardBrush()).Padding(10)
		.Visibility_Lambda([this] { return !bHasValues && Tab == EPart::Wind ? EVisibility::Visible : EVisibility::Collapsed; })
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight()[EnvironmentTabs()]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)[SNew(SWindPane, E->AsShared())]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("WindSpeed", "Speed, 10 m above the ground"), TEXT("WindSpeed"), {&rs_wind::speed, 25, true, TEXT("m/s")})]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("WindDirection", "Blows from (90 is X, 0 is Y)"), TEXT("WindDirection"), {&rs_wind::direction, 360, false, TEXT("\u00b0")})]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("Turbulence", "Turbulence (1 is usual)"), TEXT("Turbulence"), {&rs_wind::turbulence, 2, false, TEXT("")})]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("Gusts", "Gusts now and then"), TEXT("Gusts"), {&rs_wind::gust, 20, true, TEXT("m/s")})]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)
			[
				Button(LOCTEXT("GustNow", "Gust now"), LOCTEXT("GustNowTip", "One gust, as strong as the slider says, or else 6 m/s"),
					[this, E] { E->Gust(Air.gust > 0.1 ? Air.gust : 6, Air.gust_duration > 0 ? Air.gust_duration : 4); })
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 2)[Label(LOCTEXT("Measured", "Measured wind, from ~/robosim/wind"), 9, false, Faint)]
			+ SVerticalBox::Slot().AutoHeight().MaxHeight(110)[SNew(SScrollBox) + SScrollBox::Slot()[SAssignNew(WindRows, SVerticalBox)]]
		];
}

/** Weather, temperature or wind: one card at a time. */
TSharedRef<SWidget> SRobosimEditor::EnvironmentTabs()
{
	auto One = [this](const FText& Name, const FText& Tip, EPart Which)
	{
		return Button(Name, Tip, [this, Which] { Tab = Which; if (Which == EPart::Wind) ListWinds(); }, true, TAttribute<bool>::CreateLambda([this, Which] { return Tab == Which; }));
	};
	return SNew(SHorizontalBox)
		+ SHorizontalBox::Slot().FillWidth(1).Padding(0, 0, 2, 0)[One(LOCTEXT("ToWeather", "Weather"), LOCTEXT("ToWeatherTip", "States of the sky, fog, rain and snow"), EPart::Weather)]
		+ SHorizontalBox::Slot().FillWidth(1).Padding(1, 0)[One(LOCTEXT("ToTemperature", "Air"), LOCTEXT("ToTemperatureTip", "Temperature, day and night"), EPart::Temperature)]
		+ SHorizontalBox::Slot().FillWidth(1).Padding(2, 0, 0, 0)[One(LOCTEXT("ToWind", "Wind"), LOCTEXT("ToWindTip", "Wind, gusts and measured winds"), EPart::Wind)];
}

void SRobosimEditor::ListSkies()
{
	FRobosimEditor* E = Editor.Pin().Get();
	const TArray<FString> Names = E->Skies(&SkyNow);
	if (SkyButtons->GetChildren()->Num() == Names.Num()) return;
	SkyButtons->ClearChildren();
	for (int32 I = 0; I < Names.Num(); ++I)
	{
		FString Title = Names[I].Replace(TEXT("_"), TEXT(" "));
		Title[0] = FChar::ToUpper(Title[0]);
		SkyButtons->AddSlot(I % 3, I / 3)
		[
			Button(FText::FromString(Title), LOCTEXT("SkyTip", "Makes the sky so; the sliders below change it further"), [E, Name = Names[I]] { E->SetSky(Name); }, true,
				TAttribute<bool>::CreateLambda([this, Name = Names[I]] { return SkyNow == Name; }), true)
		];
	}
}

/** The temperature of the air: set, or that of the standard atmosphere. */
TSharedRef<SWidget> SRobosimEditor::TemperatureCard()
{
	FRobosimEditor* E = Editor.Pin().Get();
	struct FKind { const TCHAR* Key; double Least, Most; const TCHAR* Format; };
	auto Slider = [this, E](const FText& Name, const TCHAR* Tag, int32 K, FKind Kind)
	{
		return SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 2)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().FillWidth(1)[Label(Name, 9, false, Faint)]
				+ SHorizontalBox::Slot().AutoWidth()[SNew(STextBlock).Font(Font(9)).ColorAndOpacity(Ink).Text_Lambda([this, K, Kind] { return FText::FromString(FString::Printf(TEXT("%.1f %s"), Warmth[K], Kind.Format)); })]
			]
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(SSlider).Tag(Tag).MinValue(Kind.Least).MaxValue(Kind.Most).IndentHandle(false).SliderBarColor(Faint).SliderHandleColor(Accent).IsFocusable(false)
				.Value_Lambda([this, K] { return float(Warmth[K]); })
				.OnMouseCaptureBegin_Lambda([this, E] { bWarmthHeld = true; WarmthBefore = E->Tell("temperature"); })
				.OnValueChanged_Lambda([this, E, K, Kind](float Value) { Warmth[K] = Value; E->Tell("temperature", FString::Printf(TEXT("%s=%.2f"), Kind.Key, Value)); })
				.OnMouseCaptureEnd_Lambda([this, E] { bWarmthHeld = false; E->Told("temperature", WarmthBefore, E->Tell("temperature"), TEXT("Changed the temperature")); })
			];
	};
	auto Set = [E](const FString& Words)
	{
		const FString Before = E->Tell("temperature"), After = E->Tell("temperature", Words);
		if (!After.IsEmpty()) E->Told("temperature", Before, After, TEXT("Changed the temperature"));
	};
	auto Day = [this, Set](const FText& Name, const FText& Tip, double Seconds)
	{
		return SNew(SBox).Padding(FMargin(1, 0))[Button(Name, Tip, [Set, Seconds] { Set(FString::Printf(TEXT("day=%.0f"), Seconds)); }, true, TAttribute<bool>::CreateLambda([this, Seconds] { return bWarmthGiven && DayLength == Seconds; }), true)];
	};
	return SNew(SBorder).BorderImage(CardBrush()).Padding(10)
		.Visibility_Lambda([this] { return !bHasValues && Tab == EPart::Temperature ? EVisibility::Visible : EVisibility::Collapsed; })
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight()[EnvironmentTabs()]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 10, 0, 0)
			[
				SNew(STextBlock).Font(Font(9)).ColorAndOpacity(Ink).AutoWrapText(true).Text_Lambda([E]
				{
					// Where the viewer stands.
					if (!E->World()) return FText();
					const FVector Eye = E->EyePlace();
					const rs_air A = E->World()->AirAt(Eye);
					const TCHAR* Falls = A.snow > 0 && A.rain > 0 ? TEXT(", sleet") : A.snow > 0 ? TEXT(", snow") : A.rain > 0 ? TEXT(", rain") : TEXT("");
					return FText::FromString(FString::Printf(TEXT("Here, %.0f m up: %.1f \u00b0C, %.0f hPa%s"), Eye.Z / 100, A.temperature, A.pressure / 100, Falls));
				})
			]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("Warmth", "At the ground"), TEXT("Temperature"), 0, {TEXT("ground"), -30, 45, TEXT("\u00b0C")})]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("Lapse", "Colder for each kilometre up"), TEXT("Lapse"), 1, {TEXT("lapse"), 0, 12, TEXT("\u00b0C")})]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("Humidity", "Humidity"), TEXT("Humidity"), 4, {TEXT("humidity"), 0, 1, TEXT("")})]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("Swing", "Day and night, up and down by"), TEXT("Swing"), 2, {TEXT("swing"), 0, 20, TEXT("\u00b0C")})]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("Hour", "Hour of the day"), TEXT("Hour"), 3, {TEXT("hour"), 0, 23.9, TEXT("h")})]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 2)[Label(LOCTEXT("DayLasts", "A day lasts"), 9, false, Faint)]
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(SUniformGridPanel)
				+ SUniformGridPanel::Slot(0, 0)[Day(LOCTEXT("Day24", "24 h"), LOCTEXT("Day24Tip", "As on Earth"), 86400)]
				+ SUniformGridPanel::Slot(1, 0)[Day(LOCTEXT("Day1", "1 h"), LOCTEXT("DayTip", "Shorter, to see it change"), 3600)]
				+ SUniformGridPanel::Slot(2, 0)[Day(LOCTEXT("Day10", "10 min"), LOCTEXT("DayTip", "Shorter, to see it change"), 600)]
				+ SUniformGridPanel::Slot(3, 0)[Day(LOCTEXT("Day2", "2 min"), LOCTEXT("DayTip", "Shorter, to see it change"), 120)]
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().FillWidth(1).Padding(0, 0, 2, 0)[Button(LOCTEXT("SunMoves", "Sun moves"), LOCTEXT("SunMovesTip", "The sun goes over the sky with the hour of the day"),
					[this, Set] { Set(bSunMoves ? TEXT("sun=no") : TEXT("sun=yes")); }, true, TAttribute<bool>::CreateLambda([this] { return bSunMoves; }), true)]
				+ SHorizontalBox::Slot().FillWidth(1).Padding(2, 0, 0, 0)[Button(LOCTEXT("Standard", "Standard air"), LOCTEXT("StandardTip", "The standard atmosphere for the height of the place; rain stays rain and snow stays snow"),
					[Set] { Set(TEXT("given=no")); }, true, TAttribute<bool>::CreateLambda([this] { return !bWarmthGiven; }), true)]
			]
		];
}

void SRobosimEditor::HearTemperature()
{
	const FString Told = Editor.Pin()->Tell("temperature");
	TArray<FString> All;
	Told.ParseIntoArrayWS(All);
	auto Number = [&](const TCHAR* Key, double& To)
	{
		for (const FString& One : All)
			if (One.StartsWith(Key)) To = FCString::Atod(*One.Mid(FCString::Strlen(Key)));
	};
	bWarmthGiven = Told.Contains(TEXT("given=yes"));
	bSunMoves = Told.Contains(TEXT("sun=yes"));
	Number(TEXT("day="), DayLength);
	Number(TEXT("hour="), Warmth[3]);
	if (bWarmthHeld) return;
	Number(TEXT("ground="), Warmth[0]);
	Number(TEXT("lapse="), Warmth[1]);
	Number(TEXT("swing="), Warmth[2]);
	Number(TEXT("humidity="), Warmth[4]);
}

void SRobosimEditor::ListWinds()
{
	FRobosimEditor* E = Editor.Pin().Get();
	Winds = FRobosimEditor::WindRecords();
	WindRows->ClearChildren();
	for (int32 I = -1; I < Winds.Num(); ++I)
	{
		const FString Name = I < 0 ? FString() : Winds[I];
		WindRows->AddSlot().AutoHeight().Padding(0, 2)
		[
			Button(I < 0 ? LOCTEXT("NoRecord", "None: as set above") : FText::FromString(Name), LOCTEXT("RecordTip", "Blows as it was measured, again and again"),
				[this, E, Name]
				{
					const rs_wind Before = E->GetWind();
					rs_wind To = Before;
					FCStringAnsi::Strncpy(To.record, TCHAR_TO_UTF8(*Name), sizeof To.record);
					E->WindChanged(Before, To);
				}, true, TAttribute<bool>::CreateLambda([this, Name] { return Name.Equals(UTF8_TO_TCHAR(Air.record)); }))
		];
	}
}

TSharedRef<SWidget> SRobosimEditor::StatusLine()
{
	FRobosimEditor* E = Editor.Pin().Get();
	return SNew(SHorizontalBox).Visibility(EVisibility::HitTestInvisible)
		+ SHorizontalBox::Slot().AutoWidth()
		[
			SNew(SBorder).BorderImage(Panel()).Padding(FMargin(10, 5))
			[
				SNew(STextBlock).Font(Font(9)).ColorAndOpacity(Ink).Text_Lambda([this, E]
				{
					ARobosimWorld* W = E->World();
					const FRobosimRunner* Runner = W ? W->GetRunner() : nullptr;
					if (!Runner) return LOCTEXT("NoCore", "The robosim core is not loaded, see the log");
					if (Runner->HasFailed()) return LOCTEXT("Failed", "The world could not be opened, see the log");
					if (!Runner->World()) return LOCTEXT("Opening", "Opening the world...");
					return FText::FromString(FString::Printf(TEXT("%s%s     %.2f s     real time x%.2f     physics %.2f ms/step     %.0f fps"),
						*FPaths::GetBaseFilename(W->GetWorldFile()), E->HasChanges() ? TEXT(" *") : TEXT(""), W->SimSeconds(),
						W->IsPaused() ? 0.0 : Runner->RealTimeFactor(), Runner->StepMilliseconds(), FrameMs > 0 ? 1000 / FrameMs : 0));
				})
			]
		]
		+ SHorizontalBox::Slot().AutoWidth().Padding(8, 0)
		[
			SNew(SBorder).BorderImage(Panel()).Padding(FMargin(10, 5))
			.Visibility_Lambda([E] { return E->Message.IsEmpty() ? EVisibility::Hidden : EVisibility::HitTestInvisible; })
			[
				SNew(STextBlock).Font(Font(9, true)).Text_Lambda([E] { return FText::FromString(E->Message); })
				.ColorAndOpacity_Lambda([E] { return FSlateColor(E->bError ? FLinearColor(1, 0.12f, 0.08f) : Accent); })
			]
		];
}

TSharedRef<SWidget> SRobosimEditor::DialogBox()
{
	using EDialog = FRobosimEditor::EDialog;
	FRobosimEditor* E = Editor.Pin().Get();
	auto Go = [this, E]
	{
		const FString Path = PathBox->GetText().ToString().TrimStartAndEnd();
		if (Path.IsEmpty()) return;
		if (E->Dialog == EDialog::Open) E->Open(Path);
		else E->Save(Path);
	};
	return SNew(SBorder).BorderImage(Shade()).HAlign(HAlign_Center).VAlign(VAlign_Center)
		.Visibility_Lambda([E] { return E->Dialog == EDialog::None ? EVisibility::Collapsed : EVisibility::Visible; })
		[
			SNew(SBox).WidthOverride(640)
			[
				SNew(SBorder).BorderImage(Panel()).Padding(18)
				[
					SNew(SVerticalBox)
					+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 10)
					[
						SNew(STextBlock).Font(Font(14, true)).ColorAndOpacity(FLinearColor::White)
						.Text_Lambda([E] { return E->Dialog == EDialog::Save ? LOCTEXT("SaveTitle", "Save world as") : LOCTEXT("OpenTitle", "Open world"); })
					]
					+ SVerticalBox::Slot().AutoHeight().MaxHeight(340).Padding(0, 0, 0, 10)
					[
						SAssignNew(FileList, SListView<FName_>).ListItemsSource(&Files).SelectionMode(ESelectionMode::Single)
						.Visibility_Lambda([E] { return E->Dialog == EDialog::Open ? EVisibility::Visible : EVisibility::Collapsed; })
						.OnGenerateRow_Lambda([](FName_ Item, const TSharedRef<STableViewBase>& Table) -> TSharedRef<ITableRow>
						{
							return SNew(STableRow<FName_>, Table).Style(&RowStyle()).Padding(FMargin(8, 5))
							[
								SNew(SHorizontalBox)
								+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 10, 0)[Label(FText::FromString(FPaths::GetBaseFilename(*Item)), 10, true)]
								+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)
								[SNew(STextBlock).Text(FText::FromString(FPaths::GetPath(*Item))).Font(Font(8)).ColorAndOpacity(Faint).OverflowPolicy(ETextOverflowPolicy::Ellipsis)]
							];
						})
						.OnSelectionChanged_Lambda([this](FName_ Item, ESelectInfo::Type) { if (Item) PathBox->SetText(FText::FromString(*Item)); })
						.OnMouseButtonDoubleClick_Lambda([E](FName_ Item) { E->Open(*Item); })
					]
					+ SVerticalBox::Slot().AutoHeight()
					[
						SAssignNew(PathBox, SEditableTextBox).Style(&TextStyle()).Tag("Path").HintText(LOCTEXT("Path", "A world (.sdf), or a robot (.urdf, .xacro) to put into this one"))
						.OnTextCommitted_Lambda([Go](const FText&, ETextCommit::Type How) { if (How == ETextCommit::OnEnter) Go(); })
					]
					+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)
					[
						SNew(STextBlock).Font(Font(9)).ColorAndOpacity(Accent).Text_Lambda([this, E]
						{
							if (E->Dialog == EDialog::Open) return E->HasChanges() ? LOCTEXT("Lost", "The changes that are not saved will be lost.") : FText();
							return FPaths::FileExists(PathBox->GetText().ToString()) ? LOCTEXT("Replace", "This file exists and will be replaced.") : FText();
						})
					]
					+ SVerticalBox::Slot().AutoHeight().HAlign(HAlign_Right).Padding(0, 10, 0, 0)
					[
						SNew(SHorizontalBox)
						+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 6, 0)[Button(LOCTEXT("Cancel", "Cancel"), FText(), [E] { E->Dialog = EDialog::None; })]
						+ SHorizontalBox::Slot().AutoWidth()
						[Button(TAttribute<FText>::CreateLambda([E] { return E->Dialog == EDialog::Save ? LOCTEXT("SaveNow", "Save file") : LOCTEXT("OpenNow", "Open file"); }), FText(), Go, true, true)]
					]
				]
			]
		];
}

void SRobosimEditor::DialogOpened()
{
	const auto E = Editor.Pin();
	if (E->Dialog == FRobosimEditor::EDialog::Open)
	{
		Files.Reset();
		for (const FString& File : E->Worlds()) Files.Add(MakeShared<FString>(File));
		FileList->ClearSelection();
		FileList->RequestListRefresh();
		PathBox->SetText(FText());
	}
	else PathBox->SetText(FText::FromString(E->SavePath()));
	FSlateApplication::Get().SetKeyboardFocus(PathBox, EFocusCause::SetDirectly);
}

void SRobosimEditor::Tick(const FGeometry& Geometry, const double Time, const float DeltaSeconds)
{
	SCompoundWidget::Tick(Geometry, Time, DeltaSeconds);
	const auto E = Editor.Pin();
	if (!E || !E->World()) return;
	FrameMs = FMath::Lerp(FrameMs, DeltaSeconds * 1000.0, 0.05);

	if (E->bTopics && Topics != E->Views().Topics())
	{
		Topics = E->Views().Topics();
		TopicRows->RequestListRefresh();
	}
	if (LastSettings != E->Settings)
	{
		LastSettings = E->Settings;
		ListSettings();
	}
	if (Views != E->Views().Views())
	{
		Views = E->Views().Views();
		Cards->ClearChildren();
		for (const auto& View : Views) Cards->AddSlot().AutoWidth().Padding(FMargin(4, 0))[Card(View)];
	}
	if (LastNames != E->World()->ModelNames())
	{
		LastNames = E->World()->ModelNames();
		Models.Reset();
		for (const FString& Name : LastNames) Models.Add(MakeShared<FString>(Name));
		ModelList->RequestListRefresh();
		LastSelected = {TEXT("\n")}; // show the selection again
	}
	if (LastSelected != E->Selection())
	{
		LastSelected = E->Selection();
		ModelList->ClearSelection();
		for (const FName_& Item : Models)
		{
			if (!LastSelected.Contains(*Item)) continue;
			ModelList->SetItemSelection(Item, true, ESelectInfo::Direct);
			if (*Item == E->Selected) ModelList->RequestScrollIntoView(Item);
		}
	}
	const TArray<rs_joint>& Joints = E->Hands.Joints();
	bool bSame = ShownJoints.Num() == Joints.Num();
	for (int32 I = 0; bSame && I < Joints.Num(); ++I) bSame = ShownJoints[I] == Joints[I].id;
	if (!bSame)
	{
		ShownJoints.Reset();
		JointRows->ClearChildren();
		FRobosimEditor* Ed = E.Get();
		for (int32 I = 0; I < Joints.Num(); ++I)
		{
			ShownJoints.Add(Joints[I].id);
			auto Get = [Ed, I] { return Ed->Hands.Joints().IsValidIndex(I) ? Ed->Hands.Joints()[I] : rs_joint{}; };
			// An endless joint is given a speed, up to one and a half turns a second.
			const float Low = Joints[I].endless ? -10 : Joints[I].lower, High = Joints[I].endless ? 10 : Joints[I].upper;
			JointRows->AddSlot().AutoHeight().Padding(0, 6, 8, 0)
			[
				SNew(SVerticalBox)
				+ SVerticalBox::Slot().AutoHeight()
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().FillWidth(1)[SNew(STextBlock).Font(Font(9)).ColorAndOpacity(Faint).OverflowPolicy(ETextOverflowPolicy::Ellipsis).Text(FText::FromString(UTF8_TO_TCHAR(Joints[I].name)))]
					+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0, 0, 0)[SNew(STextBlock).Font(Font(9)).Text_Lambda([Get]
					{
						const rs_joint J = Get();
						const double Shown = J.endless ? J.target : J.position;
						return FText::FromString(J.slides ? FString::Printf(TEXT("%.3f m%s"), Shown, J.endless ? TEXT("/s") : TEXT("")) : FString::Printf(TEXT("%.1f\u00b0%s"), FMath::RadiansToDegrees(Shown), J.endless ? TEXT("/s") : TEXT("")));
					}).ColorAndOpacity_Lambda([Get] { return FSlateColor(Get().held ? Accent : Ink); })]
				]
				+ SVerticalBox::Slot().AutoHeight()
				[
					SNew(SSlider).Tag(FName(FString(TEXT("Joint_")) + UTF8_TO_TCHAR(Joints[I].name))).MinValue(Low).MaxValue(High).IndentHandle(false).SliderBarColor(Faint).SliderHandleColor(Accent).IsFocusable(false)
					.Value_Lambda([Get] { const rs_joint J = Get(); return float(J.held || J.endless ? J.target : J.position); })
					.OnValueChanged_Lambda([Ed, Get](float Value) { if (Ed->World()) Ed->Hands.Hold(*Ed->World(), Get().id, Value); })
				]
			];
		}
	}
	if (!bSunHeld) bHasSun = E->SunAngles(Sun[0], Sun[1]);
	if (!bSkyHeld) FromWeather(E->GetWeather(), Sky);
	if (!bAirHeld) Air = E->GetWind();
	if (Time > NextLook && !E->Selected.Len())
	{
		NextLook = Time + 0.25;
		if (Tab == EPart::Weather) ListSkies();
		if (Tab == EPart::Temperature) HearTemperature();
	}
	if (LastDialog != E->Dialog)
	{
		LastDialog = E->Dialog;
		if (LastDialog != FRobosimEditor::EDialog::None) DialogOpened();
		else FSlateApplication::Get().SetKeyboardFocus(AsShared(), EFocusCause::SetDirectly);
	}

	FTransform At;
	bHasValues = E->Pose(E->Selected, At);
	if (bHasValues)
	{
		const rs_pose P = RobosimFrames::Pose(At);
		const double W = P.q[0], X = P.q[1], Y = P.q[2], Z = P.q[3];
		const double Angles[3] = {FMath::Atan2(2 * (W * X + Y * Z), 1 - 2 * (X * X + Y * Y)), FMath::Asin(FMath::Clamp(2 * (W * Y - Z * X), -1.0, 1.0)),
			FMath::Atan2(2 * (W * Z + X * Y), 1 - 2 * (Y * Y + Z * Z))};
		for (int32 K = 0; K < 3; ++K) Values[K] = P.p[K], Values[K + 3] = FMath::RadiansToDegrees(Angles[K]);
		for (double& V : Values)
			if (FMath::Abs(V) < 5e-4) V = 0; // no "-0.00"
	}
}

FReply SRobosimEditor::OnKeyDown(const FGeometry&, const FKeyEvent& Event)
{
	const auto E = Editor.Pin();
	if (!E) return FReply::Unhandled();
	const TSharedPtr<SWidget> Focused = FSlateApplication::Get().GetUserFocusedWidget(0);
	const bool bTyping = Focused && Focused->GetTypeAsString().Contains(TEXT("EditableText"));
	if (bTyping && Event.GetKey() == EKeys::Escape)
	{
		E->Dialog = FRobosimEditor::EDialog::None;
		return FReply::Handled().SetUserFocus(AsShared());
	}
	if (!bTyping) E->Held.Add(Event.GetKey());
	if (bTyping || E->bLooking) return FReply::Unhandled(); // letters are text, or steer the camera
	if (E->Dialog != FRobosimEditor::EDialog::None && Event.GetKey() != EKeys::Escape) return FReply::Unhandled();
	return E->Key(Event.GetKey(), Event.IsControlDown(), Event.IsShiftDown()) ? FReply::Handled() : FReply::Unhandled();
}

FReply SRobosimEditor::OnKeyUp(const FGeometry&, const FKeyEvent& Event)
{
	if (const auto E = Editor.Pin()) E->Held.Remove(Event.GetKey());
	return FReply::Unhandled();
}

void SRobosimEditor::OnFocusLost(const FFocusEvent& Event)
{
	if (const auto E = Editor.Pin()) E->Held.Reset(); // the keys come up elsewhere
	SCompoundWidget::OnFocusLost(Event);
}

#undef LOCTEXT_NAMESPACE
