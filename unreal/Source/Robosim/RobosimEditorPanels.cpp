// The bar at the top, the library, the start screen, the window of a model and the small menus of the world editor.
#include "RobosimEditorUi.h"
#include "RobosimMap.h"

#include "Framework/Application/SlateApplication.h"
#include "HAL/PlatformApplicationMisc.h"
#include "HAL/PlatformProcess.h"
#include "Misc/Paths.h"
#include "RobosimAssetDrag.h"
#include "RobosimStyle.h"
#include "Widgets/Images/SImage.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SEditableTextBox.h"
#include "Widgets/Input/SMenuAnchor.h"
#include "Widgets/Input/SMultiLineEditableTextBox.h"
#include "Widgets/Layout/SBackgroundBlur.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScaleBox.h"
#include "Widgets/Layout/SScrollBox.h"
#include "Widgets/Layout/SUniformGridPanel.h"
#include "Widgets/Layout/SWrapBox.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/SOverlay.h"
#include "Widgets/Text/STextBlock.h"

#define LOCTEXT_NAMESPACE "RobosimPanels"

using namespace RobosimUi;

namespace
{
	TAttribute<bool> If(TFunction<bool()> Is) { return TAttribute<bool>::CreateLambda([Is = MoveTemp(Is)] { return Is(); }); }

	const FSlateBrush* None() { return FCoreStyle::Get().GetBrush("NoBorder"); }

	FString GroupIcon(const FString& Group)
	{
		static const TMap<FString, FString> All = {{TEXT("Vehicles"), TEXT("drone")}, {TEXT("My models"), TEXT("package")}, {TEXT("Shapes"), TEXT("shapes")}, {TEXT("Lights"), TEXT("lightbulb")},
			{TEXT("Cars"), TEXT("car")}, {TEXT("Houses"), TEXT("house")}, {TEXT("Apartments"), TEXT("building-2")}, {TEXT("Public"), TEXT("graduation-cap")}, {TEXT("Work"), TEXT("factory")},
			{TEXT("Farm"), TEXT("wheat")}, {TEXT("Roads"), TEXT("map")}, {TEXT("Street"), TEXT("lamp")}, {TEXT("Signs"), TEXT("signpost")}, {TEXT("Fences"), TEXT("fence")},
			{TEXT("Trees"), TEXT("trees")}, {TEXT("Plants"), TEXT("flower-2")}, {TEXT("Rocks"), TEXT("mountain")}, {TEXT("Garden"), TEXT("armchair")}, {TEXT("Power"), TEXT("zap")},
			{TEXT("Works"), TEXT("boxes")}, {TEXT("Building site"), TEXT("hammer")}, {TEXT("Robotics"), TEXT("bot")}, {TEXT("Vehicles of PX4"), TEXT("plane")},
			{TEXT("Robots and parts"), TEXT("cpu")}, {TEXT("Parts of worlds"), TEXT("layers")}};
		const FString* Found = All.Find(Group);
		return Found ? *Found : TEXT("box");
	}

	FString PartIcon(const FString& Kind)
	{
		static const TMap<FString, FString> All = {{TEXT("model"), TEXT("package")}, {TEXT("link"), TEXT("box")}, {TEXT("joint"), TEXT("link-2")}, {TEXT("visual"), TEXT("eye")},
			{TEXT("collision"), TEXT("square-dashed")}, {TEXT("sensor"), TEXT("radar")}, {TEXT("light"), TEXT("lightbulb")}, {TEXT("plugin"), TEXT("cpu")}, {TEXT("radio"), TEXT("radio-tower")}};
		const FString* Found = All.Find(Kind);
		return Found ? *Found : TEXT("circle");
	}

	/** What can be chosen for a setting, or nothing: then it is typed. */
	TArray<FString> Choices(const FRobosimEditor::FSetting& S)
	{
		if (S.Path.EndsWith(TEXT("#shape"))) return {TEXT("box"), TEXT("cylinder"), TEXT("sphere"), TEXT("capsule"), TEXT("ellipsoid"), TEXT("cone"), TEXT("plane")};
		if (S.Name == TEXT("type") && S.Group.StartsWith(TEXT("joint")))
			return {TEXT("fixed"), TEXT("revolute"), TEXT("continuous"), TEXT("prismatic"), TEXT("ball"), TEXT("universal"), TEXT("screw")};
		if (S.Name == TEXT("type") && S.Group.StartsWith(TEXT("light"))) return {TEXT("point"), TEXT("spot"), TEXT("directional")};
		if (S.Path.Contains(TEXT("radio|")) && S.Name == TEXT("profile"))
			return {TEXT("esp32c5_1m"), TEXT("esp32c5_6m"), TEXT("esp32c5_5g_6m"), TEXT("esp32c5_6m_tdma"), TEXT("microhard_pmddl2450"), TEXT("sx1262_lora_sf7"), TEXT("sik_433"), TEXT("sik_915"), TEXT("rfd900x"),
				TEXT("elrs_24_250hz")};
		if (S.Path.Contains(TEXT("radio|")) && S.Name == TEXT("access")) return {TEXT("csma"), TEXT("tdma")};
		if (S.Path.Contains(TEXT("radio|")) && S.Name == TEXT("antenna")) return {TEXT("dipole"), TEXT("all")};
		return {};
	}

	/** A button that opens a list. */
	TSharedRef<SWidget> Chooser(const FName& Tag, const TAttribute<FText>& Text, TArray<FString> Names, TFunction<void(const FString&)> Chosen, const TAttribute<FSlateColor>& Color = FSlateColor(Ink))
	{
		const TSharedRef<TSharedPtr<SMenuAnchor>> Anchor = MakeShared<TSharedPtr<SMenuAnchor>>();
		return SNew(SBox).Tag(Tag)
		[
			SAssignNew(*Anchor, SMenuAnchor).UseApplicationMenuStack(true)
			.OnGetMenuContent_Lambda([Anchor, Names = MoveTemp(Names), Chosen = MoveTemp(Chosen)]
			{
				const TSharedRef<SVerticalBox> Rows = SNew(SVerticalBox);
				for (const FString& N : Names)
					Rows->AddSlot().AutoHeight()
					[
						SNew(SButton).ButtonStyle(&FlatStyle()).ContentPadding(FMargin(10, 4)).Tag(FName(TEXT("Choice_") + N))
						.OnClicked_Lambda([Anchor, Chosen, N] { Chosen(N); (*Anchor)->SetIsOpen(false); return FReply::Handled(); })
						[Label(FText::FromString(N), 9)]
					];
				return SNew(SBox).MinDesiredWidth(150)[SNew(SBorder).BorderImage(CardBrush()).Padding(4)[SNew(SScrollBox) + SScrollBox::Slot()[Rows]]];
			})
			[
				SNew(SButton).ButtonStyle(&ButtonStyle()).ContentPadding(FMargin(8, 3)).IsFocusable(false).OnClicked_Lambda([Anchor] { (*Anchor)->SetIsOpen(!(*Anchor)->IsOpen()); return FReply::Handled(); })
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)[SNew(STextBlock).Text(Text).Font(Font(9)).ColorAndOpacity(Color).OverflowPolicy(ETextOverflowPolicy::Ellipsis)]
					+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(4, 0, 0, 0)[IconImage(FString(TEXT("chevron-down")), 11, FSlateColor(Faint))]
				]
			]
		];
	}

	/** Numbers with spaces between them, such as a pose: the text of one of them. */
	FString NumberOf(const FString& All, int32 Index, bool bDegrees)
	{
		TArray<FString> N;
		All.ParseIntoArrayWS(N);
		if (!N.IsValidIndex(Index)) return TEXT("0");
		if (!bDegrees) return N[Index];
		FString Out = FString::Printf(TEXT("%.3f"), FMath::RadiansToDegrees(FCString::Atod(*N[Index])));
		while (Out.EndsWith(TEXT("0"))) Out.LeftChopInline(1);
		Out.RemoveFromEnd(TEXT("."));
		return Out == TEXT("-0") ? TEXT("0") : Out;
	}

	FText Key(const TCHAR* K) { return FText::FromString(K); }
}

// The bar at the top

TSharedRef<SWidget> SRobosimEditor::Toolbar()
{
	using EMode = FRobosimEditor::EMode;
	using EDialog = FRobosimEditor::EDialog;
	FRobosimEditor* E = Editor.Pin().Get(); // the editor owns this widget
	const auto Slot = [](const TSharedRef<SHorizontalBox>& Row, TSharedRef<SWidget> Item, float Gap = 2) { Row->AddSlot().AutoWidth().VAlign(VAlign_Center).Padding(FMargin(0, 0, Gap, 0))[Item]; };
	const auto Line = [&](const TSharedRef<SHorizontalBox>& Row)
	{
		Row->AddSlot().AutoWidth().VAlign(VAlign_Center).Padding(FMargin(6, 0))[SNew(SBox).WidthOverride(1).HeightOverride(22)[SNew(SImage).Image(White()).ColorAndOpacity(FLinearColor(0.07f, 0.075f, 0.09f))]];
	};
	const TAttribute<bool> Paused = If([E] { return E->World() && E->World()->IsPaused(); });
	const TSharedRef<SHorizontalBox> Left = SNew(SHorizontalBox), Middle = SNew(SHorizontalBox), Right = SNew(SHorizontalBox);

	Slot(Left, IconButton(FString(TEXT("house")), TEXT("Home"), LOCTEXT("HomeTip", "The start screen: worlds and vehicles"), [E] { E->bHome = true; }, true, false, FText::FromString(TEXT("robosim"))));
	Line(Left);
	Slot(Left, IconButton(FString(TEXT("folder-open")), TEXT("Open"), LOCTEXT("OpenTip", "Open a world, or bring in a robot from a URDF (Ctrl+O)"), [E] { E->Dialog = EDialog::Open; }));
	Slot(Left, IconButton(FString(TEXT("save")), TEXT("Save"), LOCTEXT("SaveTip", "Save the world as SDF (Ctrl+S)"), [E] { E->Dialog = EDialog::Save; }));
	Line(Left);
	Slot(Left, IconButton(FString(TEXT("undo-2")), TEXT("Undo"), LOCTEXT("UndoTip", "Ctrl+Z"), [E] { E->Undo(); }, If([E] { return E->CanUndo(); })));
	Slot(Left, IconButton(FString(TEXT("redo-2")), TEXT("Redo"), LOCTEXT("RedoTip", "Ctrl+Shift+Z"), [E] { E->Redo(); }, If([E] { return E->CanRedo(); })));
	Line(Left);
	Slot(Left, IconButton(FString(TEXT("move")), TEXT("Move"), LOCTEXT("MoveTip", "Move the selected model (W). Hold Ctrl for steps of 0.25 m."), [E] { E->Mode = EMode::Move; }, true, If([E] { return E->Mode == EMode::Move; })));
	Slot(Left, IconButton(FString(TEXT("rotate-3d")), TEXT("Turn"), LOCTEXT("TurnTip", "Turn the selected model (E). Hold Ctrl for steps of 15 degrees."), [E] { E->Mode = EMode::Turn; }, true, If([E] { return E->Mode == EMode::Turn; })));

	Line(Left);
	using EDraw = FRobosimEditor::EDraw;
	Slot(Left, IconButton(FString(TEXT("pencil")), TEXT("Walls"), LOCTEXT("WallsTip", "Draw rooms: click the corners of the walls, then cut doors and windows"),
		[E] { E->Draw(E->Drawing == EDraw::None ? EDraw::Walls : E->Drawing); }, true, If([E] { return E->Drawing != EDraw::None; })));

	Slot(Middle, SNew(SBox).Tag("Pause")[IconButton(TAttribute<FString>::CreateLambda([Paused] { return FString(Paused.Get() ? TEXT("play") : TEXT("pause")); }), TEXT("Play"), LOCTEXT("PlayTip", "Run or stop the time (Space)"),
		[E] { E->TogglePause(); }, true, Paused, TAttribute<FText>::CreateLambda([Paused] { return Paused.Get() ? LOCTEXT("PlayText", "Play") : LOCTEXT("PauseText", "Pause"); }))]);
	Slot(Middle, IconButton(FString(TEXT("step-forward")), TEXT("Step"), LOCTEXT("StepTip", "One physics step, while the time stands"), [E] { E->StepOnce(); }, Paused));
	Slot(Middle, SNew(SBox).WidthOverride(46)[Button(TAttribute<FText>::CreateLambda([E] { return E->Pace == 0 ? LOCTEXT("PaceUsual", "1x") : E->Pace < 0 ? LOCTEXT("PaceMost", "Max") : FText::FromString(FString::Printf(TEXT("%gx"), E->Pace)); }),
		LOCTEXT("PaceTip", "How fast the time goes: a click changes it to 2, 5, as fast as this computer can, 0.1, 0.5 times"), [E] { E->NextPace(); }, true, If([E] { return E->Pace != 0; }), true)]);
	Slot(Middle, IconButton(FString(TEXT("refresh-cw")), TEXT("Reset"), LOCTEXT("ResetTip", "Everything back to the start of the time"), [E] { E->Reset(); }));

	Slot(Right, IconButton(FString(TEXT("ruler")), TEXT("Measure"), LOCTEXT("MeasureTip", "Click two points to see how far they are apart (M)"), [E] { E->bMeasuring = !E->bMeasuring, E->Measured.Reset(); }, true, If([E] { return E->bMeasuring; })));
	Slot(Right, IconButton(FString(TEXT("video")), TEXT("Follow"), LOCTEXT("FollowTip", "The camera goes along with the selected model (V). 1, 2 and 3 look from the front, the side and above; P keeps a picture."),
		[E] { E->ToggleFollow(); }, true, If([E] { return !E->Followed.IsEmpty(); })));
	Slot(Right, IconButton(FString(TEXT("map")), TEXT("Map"), LOCTEXT("MapTip", "The world from above, with the vehicles and their ways; a right click sends a drone there (N)"), [E] { E->bMap = !E->bMap; }, true, If([E] { return E->bMap; })));
	Slot(Right, IconButton(FString(TEXT("eye")), TEXT("View"), LOCTEXT("ViewTip", "What is drawn over the picture: contacts, collisions, wind, radio links, ..."), [E] { E->bMenu = !E->bMenu; }, true, If([E] { return E->bMenu; }), LOCTEXT("View", "View")));
	Line(Right);
	Slot(Right, IconButton(FString(TEXT("send")), TEXT("Publish"), LOCTEXT("PublishTip", "Send a message on a topic"), [E] { E->bPublish = !E->bPublish; }, true, If([E] { return E->bPublish; })));
	Slot(Right, IconButton(FString(TEXT("database")), TEXT("Collect"), LOCTEXT("CollectTip", "Keep what the cameras see for training: pictures, masks, depth and boxes (YOLO, COCO)"), [E] { E->ToggleCollect(); }, true,
		If([E] { return E->Collected() >= 0; }), TAttribute<FText>::CreateLambda([E] { const int64 N = E->Collected(); return N < 0 ? FText() : FText::AsNumber(N); })));
	Slot(Right, IconButton(TAttribute<FString>::CreateLambda([E] { return FString(E->bSound ? TEXT("volume-2") : TEXT("volume-x")); }), TEXT("Sound"),
		LOCTEXT("SoundTip", "Propellers, vehicles, wind, rain and thunder, as they are heard where you look from"), [E] { E->ToggleSound(); }, true, If([E] { return E->bSound; })));
	Slot(Right, IconButton(FString(TEXT("circle-help")), TEXT("Help"), LOCTEXT("HelpTip", "Keys and mouse (H)"), [E] { E->bHelp = !E->bHelp; }, true, If([E] { return E->bHelp; })), 0);

	return SNew(SBorder).BorderImage(Bar()).Padding(FMargin(10, 5))
	[
		SNew(SOverlay)
		+ SOverlay::Slot().HAlign(HAlign_Left)[Left]
		+ SOverlay::Slot().HAlign(HAlign_Center)[Middle]
		+ SOverlay::Slot().HAlign(HAlign_Right)[Right]
	];
}

TSharedRef<SWidget> SRobosimEditor::ViewMenu()
{
	FRobosimEditor* E = Editor.Pin().Get();
	const TSharedRef<SVerticalBox> Rows = SNew(SVerticalBox);
	const auto Head = [&](const FText& Text) { Rows->AddSlot().AutoHeight().Padding(8, 6, 8, 3)[Label(Text, 9, true, Faint)]; };
	const auto Row = [&](const TCHAR* Picture, const TCHAR* Name, const FText& Tip, const TCHAR* Short, TFunction<void()> Action, TAttribute<bool> On)
	{
		Rows->AddSlot().AutoHeight()
		[
			SNew(SButton).ButtonStyle(&FlatStyle()).ContentPadding(FMargin(8, 5)).IsFocusable(false).ToolTip(Hint(Tip))
			.OnClicked_Lambda([Action] { Action(); return FReply::Handled(); })
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 9, 0)[IconImage(FString(Picture), 15, TAttribute<FSlateColor>::CreateLambda([On] { return FSlateColor(On.Get() ? Accent : Ink); }))]
				+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)
				[SNew(STextBlock).Text(FText::FromString(Name)).Font(Font(10)).ColorAndOpacity_Lambda([On] { return FSlateColor(On.Get() ? Accent : Ink); })]
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[Label(FText::FromString(Short), 9, false, Faint)]
			]
		];
	};
	const auto Toggle = [&](const TCHAR* Picture, const TCHAR* Name, const FText& Tip, const TCHAR* Short, bool* What) { Row(Picture, Name, Tip, Short, [What] { *What = !*What; }, If([What] { return *What; })); };
	Head(LOCTEXT("ShowHead", "Shown for the selected model"));
	Toggle(TEXT("axis-3d"), TEXT("Frames"), LOCTEXT("FramesTip", "Links, joints, sensors and masses of the selected model"), TEXT("G"), &E->Insight.bFrames);
	Toggle(TEXT("square-dashed"), TEXT("Collisions"), LOCTEXT("CollisionsTip", "The shapes that the physics touches, which can differ from what is seen"), TEXT(""), &E->Show.bCollisions);
	Toggle(TEXT("chart-line"), TEXT("Trails"), LOCTEXT("TrailsTip", "The way that the selected model and the vehicles that fly went; in a recording, all that moves"), TEXT(""), &E->Show.bTrail);
	Head(LOCTEXT("WorldHead", "In the whole world"));
	Toggle(TEXT("crosshair"), TEXT("Contacts"), LOCTEXT("ContactsTip", "Where bodies touch, and the forces there"), TEXT("C"), &E->Insight.bContacts);
	Toggle(TEXT("info"), TEXT("Names"), LOCTEXT("NamesTip", "The names of the models nearby"), TEXT(""), &E->Show.bNames);
	Toggle(TEXT("grid-3x3"), TEXT("Grid"), LOCTEXT("GridTip", "Metres near the ground, tens and hundreds of metres from above"), TEXT(""), &E->Show.bGrid);
	Toggle(TEXT("wind"), TEXT("Wind arrows"), LOCTEXT("WindTip", "Where the air goes around the selected model, with the shelter of walls and hills"), TEXT(""), &E->Show.bWind);
	Toggle(TEXT("radio-tower"), TEXT("Radio links"), LOCTEXT("RadioTip", "Who hears whom, how strongly, and how much gets lost"), TEXT(""), &E->Show.bRadio);
	Toggle(TEXT("map"), TEXT("Show map"), LOCTEXT("ShowMapTip", "The world from above, with the vehicles and their ways"), TEXT("N"), &E->bMap);
	Row(TEXT("gauge"), TEXT("60 pictures a second"), LOCTEXT("FramesMostTip", "No more than that keeps the graphics card cool and quiet. Off: as many as it can"), TEXT(""),
		[E] { if (ARobosimWorld* Of = E->World()) Of->MostFrames = Of->MostFrames > 0 ? 0 : 60; }, If([E] { return E->World() && E->World()->MostFrames > 0; }));
	Head(LOCTEXT("LookHead", "Look from"));
	Row(TEXT("eye"), TEXT("Front"), FText(), TEXT("1"), [E] { E->LookFrom(FRobosimEditor::ESide::Front); }, false);
	Row(TEXT("eye"), TEXT("Side"), FText(), TEXT("2"), [E] { E->LookFrom(FRobosimEditor::ESide::Side); }, false);
	Row(TEXT("eye"), TEXT("Above"), FText(), TEXT("3"), [E] { E->LookFrom(FRobosimEditor::ESide::Above); }, false);
	Row(TEXT("camera"), TEXT("Keep a picture"), LOCTEXT("PictureTip", "In ~/robosim/pictures, without the panels"), TEXT("P"), [E] { E->TakePicture(); }, false);
	return SNew(SBox).WidthOverride(230).Visibility(When([E] { return E->bMenu; }))[SNew(SBorder).BorderImage(Panel()).Padding(5)[Rows]];
}

// The library

TSharedRef<SWidget> SRobosimEditor::Tile(FAsset Item)
{
	return SNew(SVerticalBox)
		+ SVerticalBox::Slot().FillHeight(1)
		[
			SNew(SOverlay)
			+ SOverlay::Slot()[Cover(Item->Picture, GroupIcon(Item->Group))]
			+ SOverlay::Slot().HAlign(HAlign_Right).VAlign(VAlign_Top).Padding(3)
			[
				SNew(SBorder).BorderImage(Panel()).Padding(3).Visibility(Item->bFlies ? EVisibility::HitTestInvisible : EVisibility::Collapsed)[IconImage(FString(TEXT("plane-takeoff")), 11, FSlateColor(Accent))]
			]
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(2, 4, 2, 0)
		[SNew(STextBlock).Text(FText::FromString(Item->Title)).Font(Font(8, true)).ColorAndOpacity(Ink).OverflowPolicy(ETextOverflowPolicy::Ellipsis)];
}

TSharedRef<SWidget> SRobosimEditor::LibraryPanel()
{
	FRobosimEditor* E = Editor.Pin().Get();
	const auto Browsing = [this, E] { return !E->bTopics && Category.IsEmpty() && WantedAsset.IsEmpty(); };
	const auto Listing = [this, E] { return !E->bTopics && !(Category.IsEmpty() && WantedAsset.IsEmpty()); };
	return SNew(SBox).WidthOverride(300)
	[
		SNew(SBorder).BorderImage(Panel()).Padding(10)
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().FillWidth(1).Padding(0, 0, 4, 0)[Button(LOCTEXT("Library", "Library"), LOCTEXT("LibraryTip", "Models to add"), [E] { E->bTopics = false; }, true, If([E] { return !E->bTopics; }))]
				+ SHorizontalBox::Slot().FillWidth(1)[Button(LOCTEXT("Topics", "Topics"), LOCTEXT("TopicsTip", "What the sensors and programs publish (T)"), [E] { E->bTopics = true; }, true, If([E] { return E->bTopics; }))]
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)
			[
				SNew(SEditableTextBox).Visibility(When([E] { return !E->bTopics; })).Style(&TextStyle()).HintText(LOCTEXT("Search", "Search the library")).Tag("Search")
				.OnTextChanged(this, &SRobosimEditor::Filter)
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 6)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
				[
					SNew(SBox).Visibility(When(Listing))
					[
						SNew(SButton).ButtonStyle(&FlatStyle()).ContentPadding(FMargin(6, 3)).IsFocusable(false).Tag("AllGroups").ToolTip(Hint(LOCTEXT("BackTip", "All groups")))
						.OnClicked_Lambda([this] { Category.Reset(); Filter(FText::FromString(WantedAsset)); return FReply::Handled(); })
						[
							SNew(SHorizontalBox)
							+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 6, 0)[IconImage(FString(TEXT("undo")), 13)]
							+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
							[SNew(STextBlock).Font(Font(10, true)).ColorAndOpacity(FLinearColor::White).Text_Lambda([this] { return Category.IsEmpty() || !WantedAsset.IsEmpty() ? LOCTEXT("Found", "Found") : FText::FromString(Category); })]
						]
					]
				]
				+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center).HAlign(HAlign_Right)
				[
					SNew(STextBlock).Font(Font(8)).ColorAndOpacity(Faint).Text_Lambda([this, E]
					{
						return E->bTopics ? LOCTEXT("TopicsHint", "Click one to see it, again to close it") : FText::Format(LOCTEXT("LibraryHint", "{0} models: drag, or double-click"), Shown.Num());
					})
				]
			]
			+ SVerticalBox::Slot().FillHeight(1)
			[
				SNew(SOverlay)
				+ SOverlay::Slot()[SNew(SBox).Visibility(When([E] { return E->bTopics; }))[TopicList()]]
				+ SOverlay::Slot()
				[
					SNew(SScrollBox).Visibility(When(Browsing))
					+ SScrollBox::Slot()[SAssignNew(GroupTiles, SUniformGridPanel).SlotPadding(FMargin(0, 0, 6, 6))]
				]
				+ SOverlay::Slot()
				[
					SAssignNew(AssetTiles, STileView<FAsset>).Visibility(When(Listing)).ListItemsSource(&Shown).SelectionMode(ESelectionMode::Single).ItemWidth(134).ItemHeight(110).ItemAlignment(EListItemAlignment::LeftAligned)
					.OnGenerateTile_Lambda([this](FAsset Item, const TSharedRef<STableViewBase>& Table) -> TSharedRef<ITableRow>
					{
						const FString About = Item->Title + (Item->About.IsEmpty() ? FString() : TEXT("\n") + Item->About) + TEXT("\n") + Item->Name;
						return SNew(STableRow<FAsset>, Table).Style(&TileRowStyle()).Padding(5).ToolTip(Hint(FText::FromString(About)))
							.OnDragDetected_Lambda([Item](const FGeometry&, const FPointerEvent&) { return FReply::Handled().BeginDragDrop(FAssetDrag::New(Item)); })[Tile(Item)];
					})
					.OnMouseButtonDoubleClick_Lambda([this](FAsset Item) { if (const auto Ed = Editor.Pin()) Ed->AddInView(*Item); })
				]
			]
		]
	];
}

void SRobosimEditor::Filter(const FText& Text)
{
	WantedAsset = Text.ToString().TrimStartAndEnd();
	TArray<FString> Words;
	WantedAsset.ParseIntoArrayWS(Words);
	const TArray<FAsset>& All = Editor.Pin()->Library();
	Shown.Reset();
	for (const FAsset& Item : All)
	{
		if (Words.IsEmpty() && !Category.IsEmpty() && Item->Group != Category) continue;
		if (!Words.ContainsByPredicate([&](const FString& W) { return !Item->Name.Contains(W) && !Item->Title.Contains(W) && !Item->Group.Contains(W); })) Shown.Add(Item);
	}
	// What is called like that comes before what only belongs to such a group.
	if (Words.Num()) Shown.StableSort([&](const FAsset& A, const FAsset& B) { const auto Of = [&](const FAsset& X) { return X->Title.StartsWith(WantedAsset) ? 0 : X->Title.Contains(WantedAsset) ? 1 : 2; }; return Of(A) < Of(B); });
	AssetTiles->RequestListRefresh();
	if (NumAssets == All.Num()) return;
	NumAssets = All.Num();
	GroupTiles->ClearChildren();
	int32 Index = 0;
	for (int32 I = 0; I < All.Num(); )
	{
		int32 End = I;
		FString First;
		for (; End < All.Num() && All[End]->Group == All[I]->Group; ++End)
			if (First.IsEmpty()) First = All[End]->Picture;
		const FString Group = All[I]->Group;
		GroupTiles->AddSlot(Index % 2, Index / 2)
		[
			SNew(SBox).HeightOverride(92)
			[
				SNew(SButton).ButtonStyle(&TileStyle()).ContentPadding(0).IsFocusable(false).Tag(FName(TEXT("Group_") + Group))
				.OnClicked_Lambda([this, Group] { Category = Group; Filter(FText()); AssetTiles->ScrollToTop(); return FReply::Handled(); })
				[
					SNew(SVerticalBox)
					+ SVerticalBox::Slot().FillHeight(1)[Cover(First, GroupIcon(Group))]
					+ SVerticalBox::Slot().AutoHeight().Padding(7, 5)
					[
						SNew(SHorizontalBox)
						+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 5, 0)[IconImage(GroupIcon(Group), 12, FSlateColor(Accent))]
						+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)[SNew(STextBlock).Text(FText::FromString(Group)).Font(Font(8, true)).ColorAndOpacity(Ink).OverflowPolicy(ETextOverflowPolicy::Ellipsis)]
						+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[Label(FText::AsNumber(End - I), 8, false, Faint)]
					]
				]
			]
		];
		++Index;
		I = End;
	}
}

// The window of a model

TSharedRef<SWidget> SRobosimEditor::Field(FSetting_ Item)
{
	const FName Tag(*(Item->Group + TEXT("|") + Item->Name));
	const auto Color = TAttribute<FSlateColor>::CreateLambda([Item] { return FSlateColor(Item->Changed() ? Accent : Ink); });
	if (Item->Value == TEXT("true") || Item->Value == TEXT("false"))
		return SNew(SBox).Tag(Tag)
			[Button(TAttribute<FText>::CreateLambda([Item] { return Item->New == TEXT("true") ? LOCTEXT("Yes", "yes") : LOCTEXT("No", "no"); }), FText(),
				[Item] { Item->New = Item->New == TEXT("true") ? TEXT("false") : TEXT("true"); }, true, If([Item] { return Item->Changed(); }), true)];
	if (const TArray<FString> Names = Choices(*Item); Names.Num())
		return Chooser(Tag, TAttribute<FText>::CreateLambda([Item] { return FText::FromString(Item->New.IsEmpty() ? TEXT("choose ...") : Item->New); }), Names, [Item](const FString& N) { Item->New = N; }, Color);
	TArray<FString> Numbers;
	Item->Value.ParseIntoArrayWS(Numbers);
	const bool bPose = Item->Name.EndsWith(TEXT("pose")) && Numbers.Num() == 6;
	if (bPose)
	{
		const TSharedRef<SVerticalBox> Rows = SNew(SVerticalBox);
		for (int32 R = 0; R < 2; ++R)
		{
			const TSharedRef<SHorizontalBox> Row = SNew(SHorizontalBox);
			for (int32 K = 0; K < 3; ++K)
			{
				const int32 I = R * 3 + K;
				static const TCHAR* Names[6] = {TEXT("x"), TEXT("y"), TEXT("z"), TEXT("roll"), TEXT("pitch"), TEXT("yaw")};
				Row->AddSlot().FillWidth(1).Padding(0, 0, K < 2 ? 3 : 0, 2)
				[
					SNew(SEditableTextBox).Style(&TextStyle()).Font(Font(8)).SelectAllTextWhenFocused(true).Tag(FName(*FString::Printf(TEXT("%s%d"), *Tag.ToString(), I)))
					.ToolTip(Hint(FText::FromString(FString(Names[I]) + (R ? TEXT(", degrees") : TEXT(", metres")))))
					.Text(FText::FromString(NumberOf(Item->New, I, R > 0)))
					.OnTextCommitted_Lambda([Item, I, R](const FText& Text, ETextCommit::Type)
					{
						double V = 0;
						if (!LexTryParseString(V, *Text.ToString().TrimStartAndEnd().Replace(TEXT(","), TEXT("."))) || NumberOf(Item->New, I, R > 0) == Text.ToString()) return;
						TArray<FString> N;
						Item->New.ParseIntoArrayWS(N);
						if (N.Num() == 6) N[I] = FString::Printf(TEXT("%.9g"), R ? FMath::DegreesToRadians(V) : V), Item->New = FString::Join(N, TEXT(" "));
					})
				];
			}
			Rows->AddSlot().AutoHeight()[Row];
		}
		return SNew(SBox).Tag(Tag)[Rows];
	}
	const TSharedRef<SWidget> Written = SNew(SEditableTextBox).Style(&TextStyle()).Font(Font(9)).SelectAllTextWhenFocused(true).Tag(Tag).Text(FText::FromString(Item->New))
		.OnTextChanged_Lambda([Item](const FText& Text) { Item->New = Text.ToString().TrimStartAndEnd(); });
	const bool bColor = Numbers.Num() >= 3 && (Item->Name.EndsWith(TEXT("diffuse")) || Item->Name.EndsWith(TEXT("ambient")) || Item->Name.EndsWith(TEXT("emissive")) || Item->Name.EndsWith(TEXT("specular")));
	if (!bColor) return Written;
	return SNew(SHorizontalBox)
		+ SHorizontalBox::Slot().FillWidth(1)[Written]
		+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(4, 0, 0, 0)
		[
			SNew(SBox).WidthOverride(18).HeightOverride(18)[SNew(SImage).Image(White()).ColorAndOpacity_Lambda([Item]
			{
				TArray<FString> N;
				Item->New.ParseIntoArrayWS(N);
				return FSlateColor(N.Num() < 3 ? FLinearColor::Black : FLinearColor(FCString::Atof(*N[0]), FCString::Atof(*N[1]), FCString::Atof(*N[2])));
			})]
		];
}

TSharedRef<SWidget> SRobosimEditor::PartTree()
{
	return SAssignNew(BranchRows, SListView<FBranch_>).ListItemsSource(&Branches).SelectionMode(ESelectionMode::Single)
		.OnGenerateRow_Lambda([](FBranch_ Item, const TSharedRef<STableViewBase>& Table) -> TSharedRef<ITableRow>
		{
			return SNew(STableRow<FBranch_>, Table).Style(&RowStyle()).Padding(FMargin(6 + Item->Depth * 12, 3, 4, 3)).ToolTip(Hint(FText::FromString(Item->Name + (Item->Detail.IsEmpty() ? FString() : TEXT("\n") + Item->Detail))))
				.Tag(FName(TEXT("Part_") + Item->Name))
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 6, 0)[IconImage(Item->Icon, 13, FSlateColor(Item->Key.StartsWith(TEXT("!")) ? Good : Faint))]
				+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)[SNew(STextBlock).Text(FText::FromString(Item->Name)).Font(Font(9)).ColorAndOpacity(Ink).OverflowPolicy(ETextOverflowPolicy::Ellipsis)]
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(4, 0, 0, 0)[Label(FText::FromString(Item->Detail.Left(14)), 8, false, Faint)]
			];
		})
		.OnSelectionChanged_Lambda([this](FBranch_ Item, ESelectInfo::Type How)
		{
			const auto E = Editor.Pin();
			if (!E || !Item || How == ESelectInfo::Direct) return;
			if (!WantedSettings.IsEmpty()) FindSettingBox->SetText(FText());
			E->ChoosePart(Item->Key);
		});
}

TSharedRef<SWidget> SRobosimEditor::SettingsBox()
{
	FRobosimEditor* E = Editor.Pin().Get();
	const auto Changes = [E]
	{
		int32 N = 0;
		for (const FSetting& S : E->Settings) N += S->Changed();
		for (const FSetting& S : E->Form) N += S->Changed() && !E->Settings.Contains(S);
		return N;
	};
	const TSharedRef<SWrapBox> Kinds = SNew(SWrapBox).UseAllottedSize(true).InnerSlotPadding(FVector2D(4, 4));
	FString Group;
	for (const FRobosimEditor::FPartKind& K : FRobosimEditor::PartKinds())
	{
		if (Group != K.Group) Kinds->AddSlot().FillEmptySpace(true).ForceNewLine(true)[SNew(SBox).Padding(FMargin(0, 3, 0, 0))[Label(FText::FromString(K.Group), 8, true, Faint)]];
		const bool bFirst = Group != K.Group;
		Group = K.Group;
		Kinds->AddSlot().ForceNewLine(bFirst)
		[
			SNew(SButton).ButtonStyle(&ButtonStyle()).ContentPadding(FMargin(8, 4)).IsFocusable(false).Tag(FName(TEXT("Add_") + K.Name))
			.OnClicked_Lambda([this, E, Name = K.Name] { bAdding = false; E->AddPart(Name); return FReply::Handled(); })
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 5, 0)[IconImage(K.Icon, 13, FSlateColor(Accent))]
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[Label(FText::FromString(K.Name), 9)]
			]
		];
	}
	const auto Keep = [this, E] { E->SaveModel(ModelNameBox->GetText().ToString()); };
	return SNew(SBox).WidthOverride(760).HeightOverride(660).Visibility(When([E] { return !E->SettingsOf.IsEmpty(); }))
	[
		SNew(SBorder).BorderImage(Panel()).Padding(12)
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 8, 0)[IconImage(FString(TEXT("settings-2")), 18, FSlateColor(Accent))]
				+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)
				[SNew(STextBlock).Font(Font(12, true)).ColorAndOpacity(FLinearColor::White).OverflowPolicy(ETextOverflowPolicy::Ellipsis).Text_Lambda([E] { return FText::FromString(E->SettingsOf); })]
				+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 4, 0)
				[
					SNew(SBox).WidthOverride(140)
					[SAssignNew(ModelNameBox, SEditableTextBox).Style(&TextStyle()).Font(Font(9)).Tag("ModelName").HintText(LOCTEXT("OwnName", "name of my model"))
						.OnTextCommitted_Lambda([Keep](const FText&, ETextCommit::Type How) { if (How == ETextCommit::OnEnter) Keep(); })]
				]
				+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 10, 0)[IconButton(FString(TEXT("save")), TEXT("SaveModel"), LOCTEXT("SaveModelTip", "Keeps the model with its changes in ~/robosim/models; it is in the library from then on"), Keep)]
				+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 4, 0)
				[
					SNew(SBox).Tag("ApplySettings")
					[Button(TAttribute<FText>::CreateLambda([Changes] { const int32 N = Changes(); return N ? FText::Format(LOCTEXT("ApplyN", "Apply {0}"), N) : LOCTEXT("Apply", "Apply"); }),
						LOCTEXT("ApplyTip", "Those that say \"Now\" count at once. For the others the model is made anew where it is; its joints start over."), [E] { E->ApplySettings(); },
						If([Changes] { return Changes() > 0; }), If([Changes] { return Changes() > 0; }))]
				]
				+ SHorizontalBox::Slot().AutoWidth()[IconButton(FString(TEXT("x")), TEXT("CloseSettings"), LOCTEXT("CloseSettingsTip", "Close without changes (Escape)"), [E] { E->CloseSettings(); })]
			]
			+ SVerticalBox::Slot().FillHeight(1)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 10, 0)
				[
					SNew(SBox).WidthOverride(250)
					[
						SNew(SVerticalBox)
						+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 6)
						[
							SNew(SHorizontalBox)
							+ SHorizontalBox::Slot().FillWidth(1)[IconButton(FString(TEXT("plus")), TEXT("AddPart"), LOCTEXT("AddPartTip", "A shape, a link, a sensor, a lamp, a plugin or a radio, into the chosen link"), [this] { bAdding = !bAdding; }, true,
								If([this] { return bAdding; }), LOCTEXT("AddPart", "Add part"), 15)]
							+ SHorizontalBox::Slot().AutoWidth()[IconButton(FString(TEXT("copy")), TEXT("CopyPart"), LOCTEXT("CopyPartTip", "A second one of the chosen part"), [E] { E->CopyPart(); }, If([E] { return E->ChosenPart() != nullptr; }), false, FText(), 15)]
							+ SHorizontalBox::Slot().AutoWidth()[IconButton(FString(TEXT("trash-2")), TEXT("RemovePart"), LOCTEXT("RemovePartTip", "Takes the chosen part out, with all that hangs on it"), [E] { E->RemovePart(); },
								If([E] { return E->ChosenPart() != nullptr; }), false, FText(), 15)]
						]
						+ SVerticalBox::Slot().FillHeight(1)[SNew(SBorder).BorderImage(CardBrush()).Padding(4)[PartTree()]]
					]
				]
				+ SHorizontalBox::Slot().FillWidth(1)
				[
					SNew(SOverlay)
					+ SOverlay::Slot()
					[
						SNew(SVerticalBox).Visibility(When([this] { return !bAdding; }))
						+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 6)
						[
							SAssignNew(FindSettingBox, SEditableTextBox).Style(&TextStyle()).Tag("FindSetting").HintText(LOCTEXT("FindSetting", "Search in the whole model, such as: imu noise"))
							.OnTextChanged_Lambda([this](const FText& Text) { WantedSettings = Text.ToString(); ListSettings(); })
						]
						+ SVerticalBox::Slot().FillHeight(1)
						[
							SAssignNew(SettingRows, SListView<FSetting>).ListItemsSource(&ShownSettings).SelectionMode(ESelectionMode::None)
							.OnGenerateRow_Lambda([this](FSetting Item, const TSharedRef<STableViewBase>& Table) -> TSharedRef<ITableRow>
							{
								if (Item->Path.IsEmpty()) return SNew(STableRow<FSetting>, Table).Style(&RowStyle()).Padding(FMargin(2, 8, 2, 3))[Label(FText::FromString(Item->Group), 9, true, Faint)];
								FString About = Item->Group + TEXT(": ") + Item->Name;
								if (!Item->About.IsEmpty()) About += TEXT("\n\n") + Item->About;
								const bool bForm = WantedSettings.IsEmpty() && !Editor.Pin()->Part.IsEmpty() && !Editor.Pin()->Part.StartsWith(TEXT("!"));
								const bool bUnset = Item->Path.Contains(TEXT("+")) && Item->Value.IsEmpty();
								return SNew(STableRow<FSetting>, Table).Style(&RowStyle()).Padding(FMargin(8, 2)).ToolTip(Hint(FText::FromString(About)))
									[
										SNew(SHorizontalBox)
										+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center).Padding(0, 0, 8, 0)
										[
											SNew(STextBlock).Font(Font(9)).Text(FText::FromString(bForm && Item->Label.Len() ? Item->Label : Item->Name)).OverflowPolicy(ETextOverflowPolicy::Ellipsis)
											.ColorAndOpacity_Lambda([Item, bUnset] { return FSlateColor(Item->Changed() ? Accent : bUnset ? Faint : Ink); })
										]
										+ SHorizontalBox::Slot().FillWidth(1)[Field(Item)]
									];
							})
						]
					]
					+ SOverlay::Slot()[SNew(SScrollBox).Visibility(When([this] { return bAdding; })) + SScrollBox::Slot()[Kinds]]
				]
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)
			[Label(LOCTEXT("SettingsHint", "Hold the mouse over a name for what it means. Grey ones are not set and keep their usual value. Green parts change while the world runs."), 8, false, Faint)]
		]
	];
}

void SRobosimEditor::ListSettings()
{
	const auto E = Editor.Pin();
	TArray<FString> Words;
	WantedSettings.ParseIntoArrayWS(Words);
	ShownSettings.Reset();
	const FString Live = E->Part.StartsWith(TEXT("!")) ? E->Part.Mid(1) : FString();
	const bool bForm = Words.IsEmpty() && !E->Part.IsEmpty() && Live.IsEmpty();
	TArray<FSetting> All = bForm ? E->Form : E->Settings;
	// Of one part: what is set, then what could be, and last what only bodies under water need.
	const auto Rank = [](const FSetting& S) { return S->Label.Contains(TEXT("fluid_added")) ? 2 : S->Path.Contains(TEXT("+")) && S->Value.IsEmpty() ? 1 : 0; };
	if (bForm) All.StableSort([&](const FSetting& A, const FSetting& B) { return Rank(A) < Rank(B); });
	FString Group;
	for (const FSetting& S : All)
	{
		if (Words.IsEmpty() && !Live.IsEmpty() && S->Group != Live) continue;
		if (Words.ContainsByPredicate([&](const FString& Word) { return !S->Name.Contains(Word) && !S->Group.Contains(Word); })) continue;
		const FString Heading = !bForm ? S->Group : Rank(S) == 0 ? TEXT("Set") : Rank(S) == 1 ? TEXT("Not set") : TEXT("Under water");
		if (Heading != Group)
		{
			Group = Heading;
			ShownSettings.Add(MakeShared<FRobosimEditor::FSetting>());
			ShownSettings.Last()->Group = Group;
		}
		ShownSettings.Add(S);
	}
	SettingRows->RequestListRefresh();

	// The tree beside it.
	TArray<FBranch_> New;
	const auto Branch = [&](const FString& Key, const FString& Name, const FString& Icon, const FString& Detail = FString(), int32 Depth = 0) { New.Add(MakeShared<FBranch>(FBranch{Key, Name, Icon, Detail, Depth})); };
	Branch(FString(), TEXT("Everything"), TEXT("list-tree"));
	Branch(TEXT("*"), TEXT("The model itself"), TEXT("package"));
	FString Last;
	for (const FSetting& S : E->Settings)
		if (S->Group.StartsWith(TEXT("Now: ")) && S->Group != Last)
		{
			Last = S->Group;
			const FString Name = Last.Mid(5);
			const TCHAR* Icon = Name.StartsWith(TEXT("camera")) ? TEXT("camera") : Name.StartsWith(TEXT("errors")) ? TEXT("zap") : Name.StartsWith(TEXT("battery")) ? TEXT("battery-full") : Name.StartsWith(TEXT("motor")) ? TEXT("orbit")
				: Name.StartsWith(TEXT("sound")) ? TEXT("volume-2") : Name.StartsWith(TEXT("way")) ? TEXT("map-pin") : TEXT("radio-tower");
			Branch(TEXT("!") + Last, Name, Icon);
		}
	for (const auto& P : E->Parts) Branch(P->Path, P->Name.IsEmpty() ? P->Kind : P->Name, PartIcon(P->Kind), P->Detail, P->Depth);
	const bool bSame = New.Num() == Branches.Num() && !Branches.ContainsByPredicate([&, I = 0](const FBranch_& B) mutable { const FBranch_& N = New[I++]; return B->Key != N->Key || B->Name != N->Name || B->Detail != N->Detail; });
	if (!bSame)
	{
		Branches = MoveTemp(New);
		BranchRows->RequestListRefresh();
	}
	for (const FBranch_& B : Branches)
		if (B->Key == E->Part && !BranchRows->IsItemSelected(B)) BranchRows->SetSelection(B, ESelectInfo::Direct);
}

// The start screen

TSharedRef<SWidget> SRobosimEditor::HomeBox()
{
	FRobosimEditor* E = Editor.Pin().Get();
	HomeSky = TEXT(""), HomePhysics = FRobosimEditor::Physics();
	const auto Go = [this, E]
	{
		if (HomeWorld.IsEmpty()) return;
		if (HomeWorld.StartsWith(TEXT("pack:")))
		{
			if (const auto* P = E->PackOf(HomeWorld.Mid(5)); P && P->State != FRobosimEditor::EPack::Coming) E->Pack(TEXT("add"), P->Name);
			return;
		}
		E->Start(HomeWorld, HomeVehicle, HomeLink, HomeSky, HomePhysics);
	};
	const auto Head = [](const TCHAR* Number, const FText& Title, const FText& More)
	{
		return SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 9, 0)
			[SNew(SBox).WidthOverride(22).HeightOverride(22)[SNew(SBorder).BorderImage(White()).BorderBackgroundColor(Accent).HAlign(HAlign_Center).VAlign(VAlign_Center).Padding(0)[Label(FText::FromString(Number), 10, true, FLinearColor::White)]]]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[Label(Title, 13, true, FLinearColor::White)]
			+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center).Padding(10, 2, 0, 0)[Label(More, 9, false, Faint)];
	};
	const auto Open = [](const TCHAR* Address) { return [Address] { FPlatformProcess::LaunchURL(Address, nullptr, nullptr); }; };
	return SNew(SOverlay).Visibility(When([E] { return E->bHome; }))
		+ SOverlay::Slot()[SNew(SBackgroundBlur).BlurStrength(14)[SNew(SBorder).BorderImage(Shade()).Padding(0)]]
		+ SOverlay::Slot().HAlign(HAlign_Center).VAlign(VAlign_Center).Padding(24)
		[
			SNew(SBox).WidthOverride(1240).MaxDesiredHeight(940)
			[
				SNew(SBorder).BorderImage(Panel()).Padding(FMargin(26, 20))
				[
					SNew(SVerticalBox)
					+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 16)
					[
						SNew(SHorizontalBox)
						+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 14, 0)
						[SNew(SBox).WidthOverride(52).HeightOverride(52)[Cover(UiFolder() / TEXT("robosim_256.png"), TEXT("drone"), 0)]]
						+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)
						[
							SNew(SVerticalBox)
							+ SVerticalBox::Slot().AutoHeight()[Label(FText::FromString(TEXT("robosim")), 24, true, FLinearColor::White)]
							+ SVerticalBox::Slot().AutoHeight()[Label(LOCTEXT("Slogan", "Fly and test robots where they cannot break"), 10, false, Ink)]
						]
						+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[IconButton(FString(TEXT("folder-open")), TEXT("HomeOpen"), LOCTEXT("HomeOpenTip", "A world of your own (.sdf)"),
							[E] { E->bHome = false; E->Dialog = FRobosimEditor::EDialog::Open; }, true, false, LOCTEXT("HomeOpen", "Open a file"))]
						+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[SNew(SBox).Visibility(When([E] { return E->Packs.Num() > 0; }))[IconButton(FString(TEXT("download")), TEXT("HomePacks"), LOCTEXT("HomePacksTip", "More worlds and models to download"),
							[E] { E->bPacks = true; }, true, false, LOCTEXT("HomePacks", "Add-ons"))]]
						+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[IconButton(FString(TEXT("circle-help")), TEXT("HomeHelp"), LOCTEXT("HomeHelpTip", "Keys and mouse"), [E] { E->bHelp = true; }, true, false, LOCTEXT("HomeHelp", "Keys"))]
						+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[IconButton(FString(TEXT("book-open")), TEXT("HomeDocs"), LOCTEXT("HomeDocsTip", "Opens the documentation in the browser"),
							Open(TEXT("https://github.com/mrecepaskar/robosim/tree/main/docs")), true, false, LOCTEXT("HomeDocs", "Documentation"))]
						+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[IconButton(FString(TEXT("x")), TEXT("HomeClose"), LOCTEXT("HomeCloseTip", "Go on with the world that is open"), [E] { E->bHome = false; })]
					]
					+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)[Head(TEXT("1"), LOCTEXT("ChooseWorld", "World"), LOCTEXT("ChooseWorldMore", "a double click opens it at once"))]
					+ SVerticalBox::Slot().AutoHeight().MaxHeight(338).Padding(0, 0, 0, 14)[SNew(SScrollBox) + SScrollBox::Slot()[SAssignNew(WorldTiles, SWrapBox).UseAllottedSize(true).InnerSlotPadding(FVector2D(8, 8))]]
					+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)[Head(TEXT("2"), LOCTEXT("ChooseVehicle", "Vehicle"), LOCTEXT("ChooseVehicleMore", "it comes with PX4 and is ready to take off"))]
					+ SVerticalBox::Slot().FillHeight(1).Padding(0, 0, 0, 14)[SNew(SScrollBox) + SScrollBox::Slot()[SAssignNew(VehicleTiles, SWrapBox).UseAllottedSize(true).InnerSlotPadding(FVector2D(8, 8))]]
					+ SVerticalBox::Slot().AutoHeight()
					[
						SNew(SHorizontalBox)
						+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[Head(TEXT("3"), LOCTEXT("ChooseRest", "Sky, radio, physics"), FText())]
						+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(16, 0, 8, 0)
						[
							SNew(SBox).WidthOverride(190)
							[Chooser("HomeSky", TAttribute<FText>::CreateLambda([this] { return FText::FromString(HomeSky.IsEmpty() ? TEXT("Sky: as the world has it") : TEXT("Sky: ") + HomeSky.Replace(TEXT("_"), TEXT(" "))); }),
								{TEXT("as the world has it"), TEXT("clear"), TEXT("few_clouds"), TEXT("partly_cloudy"), TEXT("overcast"), TEXT("mist"), TEXT("fog"), TEXT("drizzle"), TEXT("rain"), TEXT("heavy_rain"), TEXT("storm"), TEXT("light_snow"), TEXT("snow"), TEXT("blizzard"), TEXT("after_snow")},
								[this](const FString& N) { HomeSky = N.Contains(TEXT(" ")) ? FString() : N; })]
						]
						+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
						[
							SNew(SBox).WidthOverride(250).ToolTip(Hint(LOCTEXT("HomeRadioTip", "With a module, PX4 and the ground station talk through a modelled radio with range, walls and losses. It needs QGroundControl on the other end.")))
							[Chooser("HomeRadio", TAttribute<FText>::CreateLambda([this] { return FText::FromString(HomeLink.IsEmpty() ? TEXT("Radio: none, PX4 flies without") : TEXT("Radio: ") + HomeLink); }),
								{TEXT("none"), TEXT("esp32c5_1m"), TEXT("esp32c5_6m"), TEXT("esp32c5_5g_6m"), TEXT("microhard_pmddl2450"), TEXT("sx1262_lora_sf7"), TEXT("sik_433"), TEXT("sik_915"), TEXT("rfd900x")},
								[this](const FString& N) { HomeLink = N == TEXT("none") ? FString() : N; })]
						]
						+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(8, 0, 0, 0)
						[
							SNew(SBox).WidthOverride(190).ToolTip(Hint(LOCTEXT("HomePhysicsTip", "The engine that moves the bodies. The usual one is right for nearly everything; docs/physics.md compares them.")))
							[Chooser("HomePhysics", TAttribute<FText>::CreateLambda([this] { return FText::FromString(TEXT("Physics: ") + (HomePhysics.IsEmpty() ? TEXT("the usual") : HomePhysics)); }),
								{TEXT("the usual"), TEXT("dart"), TEXT("mujoco"), TEXT("jolt"), TEXT("bullet-featherstone"), TEXT("bullet")},
								[this](const FString& N) { HomePhysics = N.Contains(TEXT(" ")) ? FString() : N; })]
						]
						+ SHorizontalBox::Slot().FillWidth(1)
						+ SHorizontalBox::Slot().AutoWidth()
						[
							SNew(SButton).ButtonStyle(&AccentStyle()).ContentPadding(FMargin(30, 10)).IsFocusable(false).Tag("Start").IsEnabled(If([this] { return !HomeWorld.IsEmpty(); }))
							.OnClicked_Lambda([Go] { Go(); return FReply::Handled(); })
							[
								SNew(SHorizontalBox)
								+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 9, 0)[IconImage(TAttribute<FString>::CreateLambda([this] { return FString(HomeWorld.StartsWith(TEXT("pack:")) ? TEXT("download") : TEXT("play")); }), 17, FSlateColor(FLinearColor::White))]
								+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[SNew(STextBlock).Font(Font(13, true)).ColorAndOpacity(FLinearColor::White).Text_Lambda([this, E]
								{
									if (!HomeWorld.StartsWith(TEXT("pack:"))) return LOCTEXT("StartNow", "Start");
									const auto* P = E->PackOf(HomeWorld.Mid(5));
									if (P && P->State == FRobosimEditor::EPack::Coming) return FText::Format(LOCTEXT("StartComing", "Downloading {0}"), FText::AsPercent(P->Share));
									return FText::Format(LOCTEXT("StartFetch", "Download {0}"), SizeOfFile(E->PackDownload(HomeWorld.Mid(5))));
								})]
							]
						]
					]
				]
			]
		];
}

void SRobosimEditor::ListHome()
{
	const auto E = Editor.Pin();
	bHomeListed = true;
	const auto Card = [](TSharedRef<SWidget> Content, const FVector2D& Size, const FString& Tag, const FString& Tip, TFunction<bool()> Is, TFunction<void(bool)> Clicked) -> TSharedRef<SWidget>
	{
		const auto Down = [Clicked](bool bTwice) { return FPointerEventHandler::CreateLambda([Clicked, bTwice](const FGeometry&, const FPointerEvent& Event)
		{
			if (Event.GetEffectingButton() != EKeys::LeftMouseButton) return FReply::Unhandled();
			Clicked(bTwice);
			return FReply::Handled();
		}); };
		return SNew(SBox).WidthOverride(Size.X).HeightOverride(Size.Y).Tag(FName(Tag)).ToolTip(Hint(FText::FromString(Tip)))
		[
			SNew(SBorder).BorderImage(White()).Padding(2).BorderBackgroundColor_Lambda([Is] { return FSlateColor(Is() ? Accent : FLinearColor(0.03f, 0.034f, 0.042f)); })
			.OnMouseButtonDown(Down(false)).OnMouseDoubleClick(Down(true))
			[SNew(SBorder).BorderImage(CardBrush()).Padding(0)[Content]]
		];
	};
	WorldTiles->ClearChildren();
	const TArray<FRobosimEditor::FWorldCard> Worlds = E->WorldCards();
	if (HomeWorld.StartsWith(TEXT("pack:"))) // it came while its card was chosen
		if (const auto* P = E->PackOf(HomeWorld.Mid(5)); P && P->Worlds.Num() && (P->State == FRobosimEditor::EPack::Here || P->State == FRobosimEditor::EPack::Old))
			for (const FRobosimEditor::FWorldCard& W : Worlds)
				if (FPaths::GetBaseFilename(W.File) == P->Worlds[0]) HomeWorld = W.File;
	if (!HomeWorld.IsEmpty() && !HomeWorld.StartsWith(TEXT("pack:")) && !FPaths::FileExists(HomeWorld)) HomeWorld.Reset(); // of an add-on that was deleted
	if (HomeWorld.IsEmpty() && Worlds.Num()) HomeWorld = Worlds[0].File;
	const auto AddOns = [&]
	{
		for (const FRobosimEditor::FPack& P : E->Packs)
		{
			if (P.Worlds.IsEmpty() || Worlds.ContainsByPredicate([&](const auto& W) { return FPaths::GetBaseFilename(W.File) == P.Worlds[0]; })) continue;
			const TSharedRef<SWidget> Shot = Cover(P.Picture, TEXT("map"), 4);
			Shot->SetRenderOpacity(0.45f);
			WorldTiles->AddSlot().VAlign(VAlign_Top)[Card(
				SNew(SVerticalBox)
				+ SVerticalBox::Slot().FillHeight(1)[Shot]
				+ SVerticalBox::Slot().AutoHeight().Padding(8, 5, 8, 7)
				[
					SNew(SVerticalBox)
					+ SVerticalBox::Slot().AutoHeight()[SNew(STextBlock).Text(FText::FromString(P.Title)).Font(Font(10, true)).ColorAndOpacity(FLinearColor::White).OverflowPolicy(ETextOverflowPolicy::Ellipsis)]
					+ SVerticalBox::Slot().AutoHeight()[PackState(P.Name)]
				],
				FVector2D(187, 156), TEXT("World_") + P.Worlds[0], P.Title + TEXT("\n") + P.About, [this, Name = P.Name] { return HomeWorld == TEXT("pack:") + Name; },
				[this, E = E.Get(), Name = P.Name](bool bTwice)
				{
					HomeWorld = TEXT("pack:") + Name;
					if (const auto* Now = E->PackOf(Name); bTwice && Now && Now->State == FRobosimEditor::EPack::Away) E->Pack(TEXT("add"), Name);
				})];
		}
	};
	bool bAddOns = false;
	for (const FRobosimEditor::FWorldCard& W : Worlds)
	{
		const bool bBig = !W.Picture.IsEmpty();
		if (!bBig && !bAddOns) bAddOns = true, AddOns(); // after ours with pictures, before the others
		const TSharedRef<SVerticalBox> Text = SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight()[SNew(STextBlock).Text(FText::FromString(W.Title)).Font(Font(10, true)).ColorAndOpacity(FLinearColor::White).OverflowPolicy(ETextOverflowPolicy::Ellipsis)]
			+ SVerticalBox::Slot().AutoHeight()[SNew(STextBlock).Text(FText::FromString(W.About)).Font(Font(8)).ColorAndOpacity(Ink * 0.75f).OverflowPolicy(ETextOverflowPolicy::Ellipsis)];
		const TSharedRef<SVerticalBox> Content = SNew(SVerticalBox);
		if (bBig) Content->AddSlot().FillHeight(1)[Cover(W.Picture, TEXT("map"), 4)];
		Content->AddSlot().AutoHeight().Padding(8, 5, 8, 7)[Text];
		WorldTiles->AddSlot().VAlign(VAlign_Top)[Card(Content, FVector2D(187, bBig ? 156 : 50), TEXT("World_") + FPaths::GetBaseFilename(W.File), W.Title + TEXT("\n") + W.About + TEXT("\n") + W.File, [this, File = W.File] { return HomeWorld == File; },
			[this, E = E.Get(), File = W.File](bool bTwice) { HomeWorld = File; if (bTwice) E->Start(HomeWorld, HomeVehicle, HomeLink, HomeSky, HomePhysics); })];
	}
	if (!bAddOns) AddOns();
	VehicleTiles->ClearChildren();
	const auto Vehicle = [&](const FString& Name, const FString& Title, const FString& About, const FString& Shot, const TCHAR* Instead)
	{
		VehicleTiles->AddSlot()[Card(
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().FillHeight(1)[Cover(Shot, Instead, 4)]
			+ SVerticalBox::Slot().AutoHeight().Padding(6, 4)[SNew(STextBlock).Text(FText::FromString(Title)).Font(Font(8, true)).ColorAndOpacity(FLinearColor::White).OverflowPolicy(ETextOverflowPolicy::Ellipsis)],
			FVector2D(122, 98), TEXT("Vehicle_") + (Name.IsEmpty() ? TEXT("none") : Name), Title + (About.IsEmpty() ? FString() : TEXT("\n") + About), [this, Name] { return HomeVehicle == Name; }, [this, Name](bool) { HomeVehicle = Name; })];
	};
	Vehicle(FString(), TEXT("None"), TEXT("Only the world"), FString(), TEXT("eye"));
	if (!E->CanFly()) return;
	for (const TCHAR* Group : {TEXT("Vehicles"), TEXT("Vehicles of PX4")})
		for (const FAsset& A : E->Library())
			if (A->bFlies && A->Group == Group) Vehicle(A->Name, A->Title, A->About, A->Picture, TEXT("plane"));
}

// Menus and cards

TSharedRef<SWidget> SRobosimEditor::ContextMenu()
{
	FRobosimEditor* E = Editor.Pin().Get();
	const TSharedRef<SVerticalBox> Rows = SNew(SVerticalBox);
	const auto Row = [&](const TCHAR* Icon, const FText& Text, const TCHAR* Short, TFunction<void()> Action, TFunction<bool()> Is)
	{
		Rows->AddSlot().AutoHeight()
		[
			SNew(SButton).ButtonStyle(&FlatStyle()).ContentPadding(FMargin(9, 5)).IsFocusable(false).Visibility(When(MoveTemp(Is))).Tag(FName(TEXT("Menu_") + Text.ToString()))
			.OnClicked_Lambda([E, Action = MoveTemp(Action)] { Action(); E->Context.Reset(); return FReply::Handled(); })
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 9, 0)[IconImage(FString(Icon), 14, FSlateColor(Ink))]
				+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)[Label(Text, 9)]
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(12, 0, 0, 0)[Label(Key(Short), 8, false, Faint)]
			]
		];
	};
	const auto Model = [E] { return !E->ContextOf.IsEmpty(); };
	const auto Ground = [E] { return E->ContextOf.IsEmpty(); };
	const auto Always = [] { return true; };
	const auto Ready = [E] { const auto* F = E->FlightOf(E->Selected); return F && F->bReady; };
	const auto Flyable = [E] { const auto A = E->AssetOf(E->ContextOf); return A && A->bFlies && !E->FlightOf(E->ContextOf) && E->CanFly(); };
	Row(TEXT("plane-takeoff"), LOCTEXT("MenuStart", "Fly it with PX4"), TEXT(""), [E] { E->Fly(E->AssetOf(E->ContextOf)->Name, E->ContextOf, {}); }, Flyable);
	Row(TEXT("target"), LOCTEXT("MenuFlyHere", "Fly here"), TEXT(""), [E] { E->FlyTo(E->ContextPoint); }, Ready);
	Row(TEXT("target"), LOCTEXT("MenuFocus", "Look at it"), TEXT("F"), [E] { E->Focus(); }, Model);
	Row(TEXT("video"), LOCTEXT("MenuFollow", "Follow it"), TEXT("V"), [E] { E->ToggleFollow(); }, Model);
	Row(TEXT("settings-2"), LOCTEXT("MenuSettings", "Parts and settings"), TEXT(""), [E] { E->OpenSettings(E->ContextOf); }, Model);
	const auto Dressed = [E](ARobosimWorld::EDress As) { return [E, As] { return !E->ContextOf.IsEmpty() && E->World()->DressOf(E->ContextOf) != As; }; }; // what it is not yet
	Row(TEXT("eye"), LOCTEXT("MenuThrough", "See through it"), TEXT(""), [E] { E->World()->Dress(E->ContextOf, ARobosimWorld::EDress::Glass); }, Dressed(ARobosimWorld::EDress::Glass));
	Row(TEXT("cuboid"), LOCTEXT("MenuWire", "Wireframe"), TEXT(""), [E] { E->World()->Dress(E->ContextOf, ARobosimWorld::EDress::Wire); }, Dressed(ARobosimWorld::EDress::Wire));
	Row(TEXT("eye-off"), LOCTEXT("MenuSolid", "Solid again"), TEXT(""), [E] { E->World()->Dress(E->ContextOf, ARobosimWorld::EDress::Solid); }, Dressed(ARobosimWorld::EDress::Solid));
	Row(TEXT("copy"), LOCTEXT("MenuCopy", "Copy"), TEXT("Ctrl+C"), [E] { E->Copy(); }, Model);
	Row(TEXT("plus"), LOCTEXT("MenuDuplicate", "Second one beside it"), TEXT("Ctrl+D"), [E] { E->Duplicate(); }, Model);
	Row(TEXT("arrow-down"), LOCTEXT("MenuGround", "Put on the ground"), TEXT("B"), [E] { E->ToGround(); }, Model);
	Row(TEXT("package"), LOCTEXT("MenuPaste", "Paste here"), TEXT("Ctrl+V"), [E] { E->Paste(); }, [E] { return E->CanPaste(); });
	for (const TCHAR* Shape : {TEXT("Box"), TEXT("Cylinder"), TEXT("Sphere")})
		Row(FCString::Strcmp(Shape, TEXT("Box")) == 0 ? TEXT("box") : FCString::Strcmp(Shape, TEXT("Sphere")) == 0 ? TEXT("circle") : TEXT("cylinder"), FText::FromString(FString(Shape) + TEXT(" here")), TEXT(""), [E, Shape]
		{
			for (const FAsset& A : E->Library())
				if (A->Group == TEXT("Shapes") && A->Name == Shape) return E->Add(*A, E->ContextPoint);
		}, Ground);
	Row(TEXT("ruler"), LOCTEXT("MenuMeasure", "Measure from here"), TEXT("M"), [E] { E->bMeasuring = true, E->Measured = {E->ContextPoint}; }, Always);
	Row(TEXT("map-pin"), LOCTEXT("MenuPlace", "Copy this place"), TEXT(""), [E]
	{
		const rs_pose P = RobosimFrames::Pose(FTransform(E->ContextPoint));
		const FString Text = FString::Printf(TEXT("%.3f %.3f %.3f"), P.p[0], P.p[1], P.p[2]);
		FPlatformApplicationMisc::ClipboardCopy(*Text);
		E->Say(TEXT("In the clipboard: ") + Text);
	}, Always);
	Row(TEXT("trash-2"), LOCTEXT("MenuDelete", "Delete"), TEXT("Del"), [E] { E->Remove(); }, Model);
	const TSharedRef<SOverlay> All = SNew(SOverlay).Visibility_Lambda([E] { return E->Context ? EVisibility::SelfHitTestInvisible : EVisibility::Collapsed; });
	All->AddSlot()[SNew(SBorder).BorderImage(None()).OnMouseButtonDown_Lambda([E](const FGeometry&, const FPointerEvent&) { E->Context.Reset(); return FReply::Handled(); })];
	All->AddSlot().HAlign(HAlign_Left).VAlign(VAlign_Top).Padding(TAttribute<FMargin>::CreateLambda([this, E]
	{
		const FVector2f Size = GetTickSpaceGeometry().GetLocalSize();
		const FVector2D At = E->Context.Get(FVector2D::ZeroVector);
		return FMargin(FMath::Min(At.X * Size.X, Size.X - 240), FMath::Min(At.Y * Size.Y, Size.Y - 330), 0, 0);
	}))
	[
		SNew(SBox).WidthOverride(225)
		[
			SNew(SBorder).BorderImage(Panel()).Padding(5)
			[
				SNew(SVerticalBox)
				+ SVerticalBox::Slot().AutoHeight().Padding(9, 4, 9, 5)[SNew(STextBlock).Font(Font(9, true)).ColorAndOpacity(Accent).OverflowPolicy(ETextOverflowPolicy::Ellipsis).Text_Lambda([E]
				{
					const rs_pose P = RobosimFrames::Pose(FTransform(E->ContextPoint));
					return FText::FromString(E->ContextOf.IsEmpty() ? FString::Printf(TEXT("%.2f, %.2f, %.2f m"), P.p[0], P.p[1], P.p[2]) : E->ContextOf);
				})]
				+ SVerticalBox::Slot().AutoHeight()[Rows]
			]
		]
	];
	return All;
}

TSharedRef<SWidget> SRobosimEditor::HelpBox()
{
	FRobosimEditor* E = Editor.Pin().Get();
	const auto Part = [](const FText& Title, std::initializer_list<TPair<const TCHAR*, const TCHAR*>> Keys)
	{
		const TSharedRef<SVerticalBox> Rows = SNew(SVerticalBox) + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 6)[Label(Title, 11, true, FLinearColor::White)];
		for (const auto& [K, What] : Keys)
			Rows->AddSlot().AutoHeight().Padding(0, 2)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth()[SNew(SBox).WidthOverride(150)[Label(Key(K), 9, true, Accent)]]
				+ SHorizontalBox::Slot().FillWidth(1)[Label(Key(What), 9)]
			];
		return Rows;
	};
	return SNew(SBorder).BorderImage(Shade()).HAlign(HAlign_Center).VAlign(VAlign_Center).Visibility(When([E] { return E->bHelp; }))
		.OnMouseButtonDown_Lambda([E](const FGeometry&, const FPointerEvent&) { E->bHelp = false; return FReply::Handled(); })
		[
			SNew(SBox).WidthOverride(980)
			[
				SNew(SBorder).BorderImage(Panel()).Padding(24)
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().FillWidth(1).Padding(0, 0, 24, 0)
					[
						SNew(SVerticalBox)
						+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 14)[Part(LOCTEXT("HelpLook", "Looking around"), {
							{TEXT("Right button"), TEXT("look around; with W A S D Q E fly")}, {TEXT("Wheel"), TEXT("closer and further")}, {TEXT("Middle button"), TEXT("shift the picture")},
							{TEXT("F"), TEXT("look at the selected model")}, {TEXT("V"), TEXT("follow it")}, {TEXT("1, 2, 3"), TEXT("from the front, the side, above")}, {TEXT("P"), TEXT("keep a picture")}})]
						+ SVerticalBox::Slot().AutoHeight()[Part(LOCTEXT("HelpModels", "Models"), {
							{TEXT("Click"), TEXT("select; Shift adds one more")}, {TEXT("Right click"), TEXT("menu of a model or of a place")}, {TEXT("W, E"), TEXT("move, turn; Ctrl for steps")}, {TEXT("B"), TEXT("put on the ground")},
							{TEXT("Ctrl+C, Ctrl+V"), TEXT("copy, paste")}, {TEXT("Ctrl+D"), TEXT("a second one beside it")}, {TEXT("Del"), TEXT("delete")}, {TEXT("Ctrl+Z, Ctrl+Shift+Z"), TEXT("undo, redo")}})]
					]
					+ SHorizontalBox::Slot().FillWidth(1)
					[
						SNew(SVerticalBox)
						+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 14)[Part(LOCTEXT("HelpTime", "Time and vehicles"), {
							{TEXT("Space"), TEXT("run or stop the time")}, {TEXT("Arrow keys"), TEXT("drive the selected robot")}, {TEXT("Page up, down"), TEXT("higher, lower")}, {TEXT("R"), TEXT("draw a way for a vehicle with wheels")}, {TEXT("L"), TEXT("draw a mission for one that flies")},
							{TEXT("Drag while it runs"), TEXT("pull a body with a spring")}})]
						+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 14)[Part(LOCTEXT("HelpSee", "Seeing more"), {
							{TEXT("T"), TEXT("topics: cameras, curves, numbers")}, {TEXT("C"), TEXT("contacts and forces")}, {TEXT("G"), TEXT("links, joints and masses")}, {TEXT("M"), TEXT("measure")}, {TEXT("N"), TEXT("map")}})]
						+ SVerticalBox::Slot().AutoHeight()[Part(LOCTEXT("HelpFiles", "Files"), {
							{TEXT("Ctrl+O, Ctrl+S"), TEXT("open, save a world")}, {TEXT("Escape"), TEXT("close what is open")}, {TEXT("H"), TEXT("this list")}})]
					]
				]
			]
		];
}

TSharedRef<SWidget> SRobosimEditor::MapBox()
{
	FRobosimEditor* E = Editor.Pin().Get();
	const auto Head = [](TSharedRef<SHorizontalBox> Row, TSharedRef<SWidget> What) { Row->AddSlot().AutoWidth().VAlign(VAlign_Center)[What]; };
	const TSharedRef<SHorizontalBox> Row = SNew(SHorizontalBox);
	SAssignNew(Map, SRobosimMap, Editor.Pin().ToSharedRef()).Tag("MapView");
	Row->AddSlot().FillWidth(1).VAlign(VAlign_Center).Padding(4, 0, 0, 0)[Label(LOCTEXT("MapTitle", "Map"), 11, true, FLinearColor::White)];
	Head(Row, IconButton(FString(TEXT("map-pin")), TEXT("MapMission"), LOCTEXT("MapMissionTip", "Draw a mission for the selected vehicle (L)"), [E] { E->PlanMission(); }, true, If([E] { return !E->Planning.IsEmpty(); })));
	Head(Row, IconButton(FString(TEXT("crosshair")), TEXT("MapFollow"), LOCTEXT("MapFollowTip", "The selected model stays in the middle"), [this] { Map->bFollow = !Map->bFollow; }, true, If([this] { return Map->bFollow; })));
	Head(Row, IconButton(FString(TEXT("boxes")), TEXT("MapAll"), LOCTEXT("MapAllTip", "Everything in the world"), [this] { Map->Everything(); }));
	Head(Row, IconButton(FString(TEXT("plus")), TEXT("MapNearer"), LOCTEXT("MapNearerTip", "Nearer; the wheel of the mouse does the same"), [this] { Map->Zoom(2); }));
	Head(Row, IconButton(FString(TEXT("minus")), TEXT("MapFurther"), LOCTEXT("MapFurtherTip", "Further away"), [this] { Map->Zoom(-2); }));
	Head(Row, IconButton(FString(TEXT("square-dashed")), TEXT("MapLarge"), LOCTEXT("MapLargeTip", "Large or small"), [this] { bLargeMap = !bLargeMap; }, true, If([this] { return bLargeMap; })));
	Head(Row, IconButton(FString(TEXT("x")), TEXT("CloseMap"), FText(), [E] { E->bMap = false; }));
	return SNew(SBox).Visibility(When([E] { return E->bMap; }))
		.WidthOverride_Lambda([this] { return FOptionalSize(bLargeMap ? 900 : 420); }).HeightOverride_Lambda([this] { return FOptionalSize(bLargeMap ? 760 : 420); })
	[
		SNew(SBorder).BorderImage(Panel()).Padding(6)
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 4)[Row]
			+ SVerticalBox::Slot().FillHeight(1)[Map.ToSharedRef()]
			+ SVerticalBox::Slot().AutoHeight().Padding(4, 4, 0, 0)
			[SNew(STextBlock).Font(Font(9)).ColorAndOpacity(Faint).OverflowPolicy(ETextOverflowPolicy::Ellipsis).Text_Lambda([E]
			{
				return !E->Planning.IsEmpty() ? LOCTEXT("MapPlan", "Click adds a point, drag moves it, wheel on it: height, right click removes it")
					: LOCTEXT("MapHow", "Click selects, double click goes there, right click sends the selected drone");
			})]
		]
	];
}

TSharedRef<SWidget> SRobosimEditor::PublishBox()
{
	FRobosimEditor* E = Editor.Pin().Get();
	const auto Send = [this, E] { E->Publish(TopicBox->GetText().ToString().TrimStartAndEnd(), TypeBox->GetText().ToString().TrimStartAndEnd(), MessageBox->GetText().ToString()); };
	return SNew(SBox).WidthOverride(430).Visibility(When([E] { return E->bPublish; }))
	[
		SNew(SBorder).BorderImage(Panel()).Padding(12)
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)[Label(LOCTEXT("PublishTitle", "Send a message"), 12, true, FLinearColor::White)]
				+ SHorizontalBox::Slot().AutoWidth()[IconButton(FString(TEXT("x")), TEXT("ClosePublish"), FText(), [E] { E->bPublish = false; })]
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 5)
			[
				SAssignNew(TopicBox, SEditableTextBox).Style(&TextStyle()).Tag("PublishTopic").HintText(LOCTEXT("PublishTopic", "Topic, such as /model/rover/cmd_vel"))
				.OnTextChanged_Lambda([this, E](const FText& Text)
				{
					// The type of a topic that is there already is known.
					for (const auto& T : E->Views().Topics())
						if (T->Name == Text.ToString()) TypeBox->SetText(FText::FromString(T->Type));
				})
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 5)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().FillWidth(1).Padding(0, 0, 4, 0)[SAssignNew(TypeBox, SEditableTextBox).Style(&TextStyle()).Tag("PublishType").HintText(LOCTEXT("PublishType", "Type, such as gz.msgs.Twist"))]
				+ SHorizontalBox::Slot().AutoWidth()
				[Button(LOCTEXT("Blank", "Fields"), LOCTEXT("BlankTip", "Writes all fields of this type, to fill in"), [this, E]
				{
					const FString Answer = E->Tell("publish", TEXT("type=") + TypeBox->GetText().ToString().TrimStartAndEnd());
					for (const auto& [K, V] : ParseWords(Answer))
						if (K == TEXT("message")) MessageBox->SetText(FText::FromString(V));
				})]
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 6)
			[
				SNew(SBox).HeightOverride(130)
				[SAssignNew(MessageBox, SMultiLineEditableTextBox).Style(&TextStyle()).Font(FCoreStyle::GetDefaultFontStyle("Mono", 9)).Tag("PublishMessage").HintText(LOCTEXT("PublishMessage", "linear { x: 1 } angular { z: 0.3 }"))]
			]
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 4, 0)[SNew(SBox).Tag("SendMessage")[Button(LOCTEXT("Send", "Send"), LOCTEXT("SendTip", "Once"), Send, true, true)]]
				+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 4, 0)[Button(LOCTEXT("SendOften", "10 times a second"), LOCTEXT("SendOftenTip", "Until it is clicked again, for what wants to hear all the time"),
					[this] { RepeatEvery = RepeatEvery > 0 ? 0 : 0.1; }, true, If([this] { return RepeatEvery > 0; }))]
			]
		]
	];
}

TSharedRef<SWidget> SRobosimEditor::FlyCard()
{
	FRobosimEditor* E = Editor.Pin().Get();
	const auto Flight = [E] { return E->FlightOf(E->Selected); };
	const auto Ready = [Flight] { const auto* F = Flight(); return F && F->bReady; };
	const auto Order = [E](const TCHAR* Icon, const TCHAR* Name, const FText& Tip, const FText& Text, const TCHAR* Words)
	{
		return IconButton(FString(Icon), Name, Tip, [E, Words] { E->Do(Words); }, true, If([] { return false; }), Text, 14);
	};
	return SNew(SBorder).BorderImage(CardBrush()).Padding(10).Visibility(When([E, Flight] { const auto A = E->AssetOf(E->Selected); return Flight() || (A && A->bFlies && E->CanFly()); }))
	[
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 6)
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 7, 0)[IconImage(FString(TEXT("plane")), 14, FSlateColor(Accent))]
			+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)[Label(LOCTEXT("Autopilot", "Autopilot PX4"), 10, true)]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[SNew(STextBlock).Font(Font(8, true)).Text_Lambda([Flight, Ready, E]
				{ return !Flight() ? LOCTEXT("FlyOff", "off") : !Ready() ? LOCTEXT("FlyStarts", "starts ...") : E->IsDoing() ? LOCTEXT("FlyBusy", "at work ...") : LOCTEXT("FlyReady", "ready"); })
				.ColorAndOpacity_Lambda([Flight, Ready] { return FSlateColor(!Flight() ? Faint : Ready() ? Good : Middling); })]
		]
		+ SVerticalBox::Slot().AutoHeight()
		[
			SNew(SBox).Tag("StartPx4").Visibility(When([Flight] { return !Flight(); }))
			[Button(LOCTEXT("FlyStart", "Start PX4"), LOCTEXT("FlyStartTip", "This vehicle flies with an autopilot of its own; several can fly together"), [E] { if (const auto A = E->AssetOf(E->Selected)) E->Fly(A->Name, E->Selected, {}); }, true, true)]
		]
		+ SVerticalBox::Slot().AutoHeight()
		[
			SNew(SWrapBox).UseAllottedSize(true).Visibility(When(Ready))
			+ SWrapBox::Slot()[Order(TEXT("plane-takeoff"), TEXT("Takeoff"), FText(), LOCTEXT("Takeoff", "Take off"), TEXT("takeoff"))]
			+ SWrapBox::Slot()[Order(TEXT("plane-landing"), TEXT("Land"), LOCTEXT("LandTip", "Where it is; an aeroplane on the runway where it took off"), LOCTEXT("Land", "Land"), TEXT("land"))]
			+ SWrapBox::Slot()[IconButton(FString(TEXT("target")), TEXT("FlyTo"), LOCTEXT("FlyToTip", "Click in the picture where it shall fly"), [E] { E->bFlyTo = !E->bFlyTo; }, true, If([E] { return E->bFlyTo; }), LOCTEXT("FlyTo", "Fly to ..."), 14)]
			+ SWrapBox::Slot()[IconButton(FString(TEXT("map-pin")), TEXT("Mission"), LOCTEXT("MissionTip", "Draw its way on the map or in the picture, point by point (L)"), [E] { E->PlanMission(); }, true,
				If([E] { return !E->Planning.IsEmpty(); }), LOCTEXT("Mission", "Mission ..."), 14)]
			+ SWrapBox::Slot()[Order(TEXT("hand"), TEXT("Hold"), LOCTEXT("HoldTip", "Stay here; an aeroplane circles"), LOCTEXT("Hold", "Hold"), TEXT("flight_mode mode=hold"))]
			+ SWrapBox::Slot()[Order(TEXT("undo"), TEXT("Return"), LOCTEXT("ReturnTip", "Back to where it took off, and land"), LOCTEXT("Return", "Return"), TEXT("flight_mode mode=return"))]
			+ SWrapBox::Slot()[IconButton(FString(TEXT("x")), TEXT("StopPx4"), LOCTEXT("FlyStopTip", "Ends this PX4; what flies falls"), [E] { E->StopFlight(E->Selected); }, true, false, LOCTEXT("FlyStop", "End"), 14)]
		]
	];
}

TSharedRef<SWidget> SRobosimEditor::AlignCard()
{
	FRobosimEditor* E = Editor.Pin().Get();
	const TSharedRef<SVerticalBox> Rows = SNew(SVerticalBox);
	for (int32 Along = 0; Along < 3; ++Along)
	{
		static const TCHAR* Axes[3] = {TEXT("X"), TEXT("Y"), TEXT("Z")};
		const FLinearColor Color = Along == 0 ? Red : Along == 1 ? Green : Blue;
		const TSharedRef<SHorizontalBox> Row = SNew(SHorizontalBox) + SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 8, 0)[SNew(SBox).WidthOverride(12)[Label(Key(Axes[Along]), 9, true, Color)]];
		for (int32 How = -1; How <= 1; ++How)
			Row->AddSlot().FillWidth(1).Padding(0, 0, How < 1 ? 4 : 0, 4)
				[SNew(SBox).Tag(FName(*FString::Printf(TEXT("Align%s%d"), Axes[Along], How)))[Button(How < 0 ? LOCTEXT("AlignLow", "low") : How ? LOCTEXT("AlignHigh", "high") : LOCTEXT("AlignMiddle", "middle"),
					LOCTEXT("AlignTip", "The others line up with the one that has the handles"), [E, Along, How] { E->Align(Along, How); }, true, false, true)]];
		Rows->AddSlot().AutoHeight()[Row];
	}
	return SNew(SBox).Visibility(When([E] { return E->Others.Num() > 0; }))[Section(TEXT("align-start-vertical"), LOCTEXT("Align", "Line up"), Rows)];
}

TSharedRef<SWidget> SRobosimEditor::PushCard()
{
	FRobosimEditor* E = Editor.Pin().Get();
	const auto Value = [this](int32 I)
	{
		return SNew(SEditableTextBox).Style(&TextStyle()).Font(Font(9)).SelectAllTextWhenFocused(true).Tag(FName(*FString::Printf(TEXT("Push%d"), I))).Text(FText::FromString(FString::Printf(TEXT("%g"), PushValues[I])))
			.OnTextChanged_Lambda([this, I](const FText& Text) { double V; if (LexTryParseString(V, *Text.ToString().TrimStartAndEnd().Replace(TEXT(","), TEXT(".")))) PushValues[I] = V; });
	};
	const auto Three = [&](const FText& Name, int32 First)
	{
		return SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 3)[Label(Name, 9, false, Faint)]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 6)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().FillWidth(1).Padding(0, 0, 4, 0)[Value(First)]
				+ SHorizontalBox::Slot().FillWidth(1).Padding(0, 0, 4, 0)[Value(First + 1)]
				+ SHorizontalBox::Slot().FillWidth(1)[Value(First + 2)]
			];
	};
	return Section(TEXT("hand"), LOCTEXT("PushTitle", "Push"),
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight()[Three(LOCTEXT("PushForce", "Force x, y, z in N"), 0)]
		+ SVerticalBox::Slot().AutoHeight()[Three(LOCTEXT("PushTorque", "Torque x, y, z in Nm"), 3)]
		+ SVerticalBox::Slot().AutoHeight()
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 5, 0)[Label(LOCTEXT("PushFor", "seconds"), 9, false, Faint)]
			+ SHorizontalBox::Slot().FillWidth(1).Padding(0, 0, 4, 0)[Value(6)]
			+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 4, 0)[Button(TAttribute<FText>::CreateLambda([this] { return bPushOwn ? LOCTEXT("PushOwn", "its axes") : LOCTEXT("PushWorld", "world axes"); }),
				LOCTEXT("PushOwnTip", "Along the axes of the world or of the model"), [this] { bPushOwn = !bPushOwn; }, true, false, true)]
			+ SHorizontalBox::Slot().AutoWidth()[SNew(SBox).Tag("PushNow")[Button(LOCTEXT("PushNow", "Push"), FText(), [this, E]
				{ E->Push(FVector(PushValues[0], PushValues[1], PushValues[2]), FVector(PushValues[3], PushValues[4], PushValues[5]), PushValues[6], bPushOwn); }, true, true, true)]]
		], false);
}

#undef LOCTEXT_NAMESPACE
