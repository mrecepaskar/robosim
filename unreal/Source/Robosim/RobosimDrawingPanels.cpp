// The boxes at the top while something is drawn, and what an agent does.
#include "RobosimEditorUi.h"

#include "RobosimStyle.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SWrapBox.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Text/STextBlock.h"

#define LOCTEXT_NAMESPACE "RobosimDrawing"

using namespace RobosimUi;

namespace
{
	/** A number between a minus and a plus. */
	TSharedRef<SWidget> Stepper(const FString& Name, const FText& Tip, TFunction<FString()> Text, TFunction<void(int32)> Change)
	{
		return SNew(SHorizontalBox).ToolTip(Hint(Tip))
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[IconButton(FString(TEXT("minus")), Name + TEXT("Less"), FText(), [Change] { Change(-1); }, true, false, FText(), 12)]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[SNew(STextBlock).Font(Font(9, true)).ColorAndOpacity(Ink).Text_Lambda([Text] { return FText::FromString(Text()); })]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[IconButton(FString(TEXT("plus")), Name + TEXT("More"), FText(), [Change] { Change(1); }, true, false, FText(), 12)];
	}
}

TSharedRef<SWidget> SRobosimEditor::DrawBox()
{
	using EDraw = FRobosimEditor::EDraw;
	FRobosimEditor* E = Editor.Pin().Get(); // the editor owns this widget
	const auto If = [](TFunction<bool()> Is) { return TAttribute<bool>::CreateLambda([Is] { return Is(); }); };
	const auto Kind = [&](const TCHAR* Icon, const TCHAR* Name, const FText& Text, const FText& Tip, EDraw What)
	{
		return IconButton(FString(Icon), Name, Tip, [E, What] { E->Drawing == What ? void() : E->Draw(What); }, true, If([E, What] { return E->Drawing == What; }), Text, 14);
	};
	const auto Plan = [E] { return E->PlanNow(); };
	const auto HasStops = If([Plan] { const auto* P = Plan(); return P && P->Stops.Num(); });
	const TSharedRef<SHorizontalBox> Walls = SNew(SHorizontalBox).Visibility(When([E] { return E->Drawing != EDraw::None; }));
	const auto Add = [](const TSharedRef<SHorizontalBox>& Row, TSharedRef<SWidget> What, float Gap = 4) { Row->AddSlot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, Gap, 0)[What]; };
	Add(Walls, Kind(TEXT("pencil"), TEXT("DrawWalls"), LOCTEXT("Walls", "Walls"), LOCTEXT("WallsTip", "Click the corners of a room or of a wall"), EDraw::Walls));
	Add(Walls, Kind(TEXT("house"), TEXT("DrawDoor"), LOCTEXT("Door", "Door"), LOCTEXT("DoorTip", "Click on a wall that was drawn here"), EDraw::Door));
	Add(Walls, Kind(TEXT("grid-3x3"), TEXT("DrawWindow"), LOCTEXT("Window", "Window"), LOCTEXT("WindowTip", "Click on a wall that was drawn here"), EDraw::Window), 10);
	Add(Walls, Stepper(TEXT("WallSize"), LOCTEXT("SizeTip", "How high the walls get, or how wide the doors and windows"), [E]
	{
		return E->Drawing == EDraw::Walls ? FString::Printf(TEXT("%.1f m high"), E->WallHeight) : FString::Printf(TEXT("%.1f m wide"), E->OpeningWidth[E->Drawing == EDraw::Window]);
	}, [E](int32 By)
	{
		double& What = E->Drawing == EDraw::Walls ? E->WallHeight : E->OpeningWidth[E->Drawing == EDraw::Window];
		What = FMath::Clamp(What + By * 0.1, 0.3, 30.0);
	}), 10);
	Add(Walls, IconButton(FString(TEXT("x")), TEXT("DrawEnd"), LOCTEXT("DrawEndTip", "Done (Esc)"), [E] { E->Draw(E->Drawing); }), 0);

	const TSharedRef<SHorizontalBox> Mission = SNew(SHorizontalBox).Visibility(When([E] { return !E->Planning.IsEmpty(); }));
	Add(Mission, SNew(STextBlock).Font(Font(10, true)).ColorAndOpacity(FLinearColor::White).Text_Lambda([E, Plan]
	{
		const auto* P = Plan();
		return FText::FromString(!P ? FString() : FString::Printf(TEXT("%s:  %d points, %.0f m"), *E->Planning, P->Stops.Num(), FRobosimEditor::PlanLength(*P)));
	}), 12);
	Add(Mission, Stepper(TEXT("PlanHeight"), LOCTEXT("HeightTip", "How high above the ground the next points are; the wheel of the mouse over a point changes that one"),
		[E] { return FString::Printf(TEXT("%.0f m high"), E->PlanHeight); }, [E](int32 By) { E->PlanRaise(INDEX_NONE, By); }), 8);
	Add(Mission, Stepper(TEXT("PlanSpeed"), LOCTEXT("SpeedTip", "How fast it flies"), [Plan] { const auto* P = Plan(); return !P || P->Speed <= 0 ? FString(TEXT("usual speed")) : FString::Printf(TEXT("%.0f m/s"), P->Speed); },
		[E](int32 By)
		{
			const auto Asset = E->AssetOf(E->Planning);
			const double Usual = Asset && Asset->bWings ? 15 : 5;
			if (auto* P = E->PlanNow()) P->Speed = P->Speed <= 0 ? Usual : FMath::Clamp(P->Speed + By, 0.0, 60.0);
		}), 8);
	Add(Mission, IconButton(FString(TEXT("plane-landing")), TEXT("PlanLand"), LOCTEXT("PlanLandTip", "It lands at the end; otherwise it stays at the last point. Aeroplanes land on their runway"),
		[Plan] { if (auto* P = Plan()) P->bLand = !P->bLand; }, true, If([Plan] { const auto* P = Plan(); return P && P->bLand; }), LOCTEXT("PlanLand", "Land"), 14));
	Add(Mission, IconButton(FString(TEXT("trash-2")), TEXT("PlanClear"), LOCTEXT("PlanClearTip", "Takes all its points away"), [Plan] { if (auto* P = Plan()) P->Stops.Reset(); }, HasStops, false, FText(), 14));
	Add(Mission, IconButton(FString(TEXT("folder-open")), TEXT("PlanLoad"), LOCTEXT("PlanLoadTip", "The missions that were saved for this world"), [E] { E->LoadPlans(); }, true, false, FText(), 14));
	Add(Mission, IconButton(FString(TEXT("save")), TEXT("PlanSave"), LOCTEXT("PlanSaveTip", "Keeps the missions of all vehicles in ~/robosim/missions, as a scenario that `robosim test` flies by itself"), [E] { E->SavePlans(); }, HasStops, false, FText(), 14), 8);
	Add(Mission, SNew(SBox).Tag("PlanAll").Visibility(When([E]
	{
		int32 Count = 0;
		for (const auto& [Name, P] : E->Plans) Count += P.Stops.Num() && E->FlightOf(Name);
		return Count > 1;
	}))[Button(LOCTEXT("PlanAll", "Fly all"), LOCTEXT("PlanAllTip", "Every vehicle with a mission starts at once"), [E] { E->FlyPlans(true); }, HasStops)]);
	Add(Mission, SNew(SBox).Tag("PlanFly")[Button(LOCTEXT("PlanFly", "Fly"), LOCTEXT("PlanFlyTip", "Gives PX4 the mission; it takes off when it stands on the ground (Enter)"), [E] { E->FlyPlans(false); }, HasStops, true)]);
	Add(Mission, IconButton(FString(TEXT("x")), TEXT("PlanEnd"), LOCTEXT("PlanEndTip", "Done; the mission stays (Esc)"), [E] { E->PlanMission(); }), 0);

	return SNew(SBorder).BorderImage(Panel()).Padding(FMargin(12, 6)).Visibility(When([E] { return !E->bHome && (!E->Planning.IsEmpty() || E->Drawing != EDraw::None); }))
	[SNew(SVerticalBox) + SVerticalBox::Slot().AutoHeight()[Walls] + SVerticalBox::Slot().AutoHeight()[Mission]];
}

TSharedRef<SWidget> SRobosimEditor::AgentBox()
{
	FRobosimEditor* E = Editor.Pin().Get();
	const auto Newest = [E] { return E->Agent.Num() ? E->Agent.Last().Time + E->Agent.Last().Tool + E->Agent.Last().Given : FString(); };
	const TSharedRef<SVerticalBox> Rows = SNew(SVerticalBox);
	for (int32 I = 0; I < 6; ++I)
	{
		const auto Call = [E, I]() -> const FRobosimEditor::FAgentCall* { return E->Agent.IsValidIndex(I) ? &E->Agent[I] : nullptr; };
		Rows->AddSlot().AutoHeight().Padding(0, 3, 0, 0)
		[
			SNew(SHorizontalBox).Visibility(When([Call] { return Call() != nullptr; }))
			.ToolTipText_Lambda([Call] { const auto* C = Call(); return FText::FromString(C ? C->Tool + TEXT("(") + C->Given + TEXT(")\n") + C->Answer : FString()); })
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 7, 0)
			[
				SNew(SBox).WidthOverride(7).HeightOverride(7)
				[SNew(SBorder).BorderImage(White()).BorderBackgroundColor_Lambda([Call]
				{
					const auto* C = Call();
					return FSlateColor(!C ? Faint : C->State == TEXT("runs") ? Middling : C->State == TEXT("done") ? Good : Red);
				})]
			]
			+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 7, 0)[SNew(STextBlock).Font(Font(9, true)).ColorAndOpacity(FLinearColor::White).Text_Lambda([Call] { const auto* C = Call(); return FText::FromString(C ? C->Tool : FString()); })]
			+ SHorizontalBox::Slot().FillWidth(1)
			[
				SNew(STextBlock).Font(Font(9)).ColorAndOpacity(Ink * 0.8f).OverflowPolicy(ETextOverflowPolicy::Ellipsis)
				.Text_Lambda([Call] { const auto* C = Call(); return FText::FromString(!C ? FString() : C->Answer.IsEmpty() ? C->Given : C->Answer); })
			]
		];
	}
	return SNew(SBox).WidthOverride(520).Tag("AgentBox").Visibility(When([E, Newest] { return !E->bHome && (E->bAgentStopped || (E->Agent.Num() && E->AgentHidden != Newest())); }))
	[
		SNew(SBorder).BorderImage(Panel()).Padding(FMargin(12, 7))
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 7, 0)[IconImage(FString(TEXT("bot")), 15, FSlateColor(Accent))]
				+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)[SNew(STextBlock).Font(Font(10, true)).ColorAndOpacity(FLinearColor::White).Text_Lambda([E]
					{ return E->bAgentStopped ? LOCTEXT("AgentStopped", "The agent is stopped") : E->Agent.Num() && E->Agent.Last().State == TEXT("runs") ? LOCTEXT("AgentWorks", "An agent works here") : LOCTEXT("AgentRests", "An agent is connected"); })]
				+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0, 4, 0)[SNew(SBox).Tag("AgentStop")[Button(TAttribute<FText>::CreateLambda([E] { return E->bAgentStopped ? LOCTEXT("AgentGo", "Continue") : LOCTEXT("AgentStop", "Stop"); }),
					LOCTEXT("AgentStopTip", "Stop: what it does ends at once, what it flew holds, and it can do nothing more until you press Continue"), [E] { E->StopAgent(!E->bAgentStopped); }, true, true)]]
				+ SHorizontalBox::Slot().AutoWidth()[IconButton(FString(TEXT("x")), TEXT("AgentClose"), LOCTEXT("AgentCloseTip", "Closed until it does something new"), [E, Newest] { E->AgentHidden = Newest(); }, true, false, FText(), 14)]
			]
			+ SVerticalBox::Slot().AutoHeight()[Rows]
		]
	];
}

#undef LOCTEXT_NAMESPACE
