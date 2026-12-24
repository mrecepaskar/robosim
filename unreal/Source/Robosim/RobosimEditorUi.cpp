#include "RobosimEditorUi.h"

#include "Widgets/Input/SSlider.h"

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
		TAttribute<bool> Enabled = true, TAttribute<bool> On = false)
	{
		return SNew(SButton).ButtonStyle(&ButtonStyle()).ContentPadding(FMargin(12, 6)).IsFocusable(false).ToolTipText(Tip)
			.HAlign(HAlign_Center).VAlign(VAlign_Center).IsEnabled(Enabled)
			.OnClicked_Lambda([Action = MoveTemp(Action)] { Action(); return FReply::Handled(); })
			[
				SNew(STextBlock).Text(Text).Font(Font(10, true))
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
		return {S[0] < 0.005 ? 0 : 20000 * FMath::Pow(0.001, S[0]), 50 * S[1] * S[1], S[2], S[3]};
	}

	void FromWeather(const rs_weather& W, double* S)
	{
		S[0] = W.visibility > 0 ? FMath::Clamp(FMath::Loge(W.visibility / 20000) / FMath::Loge(0.001), 0.005, 1.0) : 0;
		S[1] = FMath::Clamp(FMath::Sqrt(W.rain / 50), 0.0, 1.0);
		S[2] = W.clouds;
		S[3] = W.wet;
	}

	FText WeatherText(const rs_weather& W, int32 K)
	{
		if (K == 0) return FText::FromString(W.visibility <= 0 ? TEXT("clear") : W.visibility >= 1000 ? FString::Printf(TEXT("see %.1f km"), W.visibility / 1000)
			: FString::Printf(TEXT("see %.0f m"), W.visibility));
		if (K == 1) return FText::FromString(FString::Printf(TEXT("%.1f mm/h"), W.rain));
		return FText::FromString(FString::Printf(TEXT("%.0f %%"), 100 * (K == 2 ? W.clouds : W.wet)));
	}
}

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
	Slot(Row, SNew(SBox).WidthOverride(74)[Button(TAttribute<FText>::CreateLambda([E] { return E->World() && E->World()->IsPaused() ? LOCTEXT("Play", "Play") : LOCTEXT("Pause", "Pause"); }),
		LOCTEXT("PlayTip", "Run or stop the time (Space)"), [E] { E->TogglePause(); })]);
	Slot(Row, Button(LOCTEXT("Step", "Step"), LOCTEXT("StepTip", "One physics step"), [E] { E->StepOnce(); },
		TAttribute<bool>::CreateLambda([E] { return E->World() && E->World()->IsPaused(); })), 0);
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
	return SNew(SBox).WidthOverride(330).HeightOverride(280)
	[
		SNew(SBorder).BorderImage(Panel()).Padding(8)
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 6)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)
				[SNew(STextBlock).Text(FText::FromString(View->Topic.Len() > 38 ? TEXT("...") + View->Topic.Right(36) : View->Topic)).Font(Font(9, true)).ColorAndOpacity(FLinearColor::White)]
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(6, 0)
				[SNew(STextBlock).Font(Font(9)).ColorAndOpacity(Accent).Text_Lambda([View] { return FText::FromString(FString::Printf(TEXT("%.1f Hz"), View->Rate)); })]
				+ SHorizontalBox::Slot().AutoWidth()[Button(LOCTEXT("CloseView", "x"), LOCTEXT("CloseViewTip", "Close"), [this, View] { if (const auto E = Editor.Pin()) E->ToggleView(View->Topic); })]
			]
			+ SVerticalBox::Slot().FillHeight(1)
			[
				SNew(SOverlay)
				+ SOverlay::Slot()
				[SNew(SScaleBox).Stretch(EStretch::ScaleToFit).Visibility_Lambda([View] { return View->Kind == RS_VIEW_IMAGE ? EVisibility::SelfHitTestInvisible : EVisibility::Collapsed; })[SNew(SImage).Image(&View->Brush)]]
				+ SOverlay::Slot()
				[
					SNew(SScrollBox).Visibility_Lambda([View] { return View->Kind == RS_VIEW_IMAGE ? EVisibility::Collapsed : EVisibility::Visible; })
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
				.Text_Lambda([View] { return FText::FromString(View->Kind == RS_VIEW_IMAGE ? View->Text : View->Kind == RS_VIEW_POINTS ? TEXT("The points are drawn in the scene") : View->Type); })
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
		];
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

/** Fog, rain, clouds and wet ground, below the sun. */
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
					// Rain makes the ground wet at once.
					if (K == 1 && Value > 0 && Sky[1] == 0) Sky[3] = 1;
					Sky[K] = Value;
					E->ChangeWeather(ToWeather(Sky));
				})
				.OnMouseCaptureEnd_Lambda([this, E] { bSkyHeld = false; E->WeatherChanged(ToWeather(SkyBefore), ToWeather(Sky)); })
			];
	};
	return SNew(SBorder).BorderImage(CardBrush()).Padding(10)
		.Visibility_Lambda([this] { return !bHasValues ? EVisibility::Visible : EVisibility::Collapsed; })
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight()[Label(LOCTEXT("Weather", "Weather"), 11, true, FLinearColor::White)]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("Fog", "Fog"), TEXT("Fog"), 0)]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("Rain", "Rain"), TEXT("Rain"), 1)]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("Clouds", "Clouds"), TEXT("Clouds"), 2)]
			+ SVerticalBox::Slot().AutoHeight()[Slider(LOCTEXT("Wet", "Wet ground"), TEXT("Wet"), 3)]
		];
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
