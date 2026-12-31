#pragma once

#include "CoreMinimal.h"
#include "Input/DragAndDrop.h"
#include "RobosimEditor.h"
#include "Widgets/SCompoundWidget.h"
#include "Widgets/Views/SListView.h"
#include "Widgets/Views/STileView.h"

class SEditableTextBox;

/** The panels of the world editor around and over the picture. */
class SRobosimEditor : public SCompoundWidget
{
public:
	SLATE_BEGIN_ARGS(SRobosimEditor) {}
	SLATE_END_ARGS()

	void Construct(const FArguments& Args, TSharedRef<FRobosimEditor> InEditor);
	virtual void Tick(const FGeometry& Geometry, const double Time, const float DeltaSeconds) override;
	virtual FReply OnKeyDown(const FGeometry& Geometry, const FKeyEvent& Event) override;
	virtual FReply OnKeyUp(const FGeometry& Geometry, const FKeyEvent& Event) override;
	virtual void OnFocusLost(const FFocusEvent& Event) override;
	virtual bool SupportsKeyboardFocus() const override { return true; }

private:
	using FAsset = TSharedPtr<FRobosimEditor::FAsset>;
	using FName_ = TSharedPtr<FString>;
	using FSetting_ = TSharedPtr<FRobosimEditor::FSetting>;
	TSharedRef<SWidget> Toolbar();
	TSharedRef<SWidget> LibraryPanel();
	TSharedRef<SWidget> TopicList();
	TSharedRef<SWidget> Card(TSharedPtr<FRobosimViews::FView> View);
	TSharedRef<SWidget> ScenePanel();
	TSharedRef<SWidget> Details();
	TSharedRef<SWidget> HandsCard();
	TSharedRef<SWidget> SettingsBox();
	void ListSettings(); // those that contain the wanted words, of the chosen part
	TSharedRef<SWidget> Field(FSetting_ Item); // what one setting is changed with
	TSharedRef<SWidget> PartTree();
	TSharedRef<SWidget> HomeBox();
	void ListHome();
	TSharedRef<SWidget> ViewMenu();
	TSharedRef<SWidget> ContextMenu();
	TSharedRef<SWidget> HelpBox();
	TSharedRef<SWidget> PublishBox();
	TSharedRef<SWidget> MapBox();
	TSharedRef<SWidget> DrawBox(); // what belongs to a mission or to walls while they are drawn
	TSharedRef<SWidget> AgentBox();
	TSharedPtr<class SRobosimMap> Map;
	bool bLargeMap = false;
	TSharedRef<SWidget> FlyCard();
	TSharedRef<SWidget> AlignCard();
	TSharedRef<SWidget> PushCard();
	TSharedRef<SWidget> Tile(FAsset Item);
	TSharedRef<SWidget> SunCard();
	TSharedRef<SWidget> WeatherCard();
	TSharedRef<SWidget> WindCard();
	TSharedRef<SWidget> TemperatureCard();
	TSharedRef<SWidget> EnvironmentTabs();
	void ListSkies();
	void ListClouds();
	void HearTemperature(); // how it is set now
	void ListWinds();
	TSharedRef<SWidget> DialogBox();
	TSharedRef<SWidget> StatusLine();
	TSharedRef<SWidget> Number(const FText& Label, int32 Index, const FLinearColor& Color);
	void Filter(const FText& Text);
	void DialogOpened();

	TWeakPtr<FRobosimEditor> Editor;
	TArray<FAsset> Shown;
	TArray<FName_> Models, Files;
	TArray<FString> LastNames;
	TArray<FString> LastSelected;
	double Sun[2] = {}, SunBefore[2] = {}; // height and direction
	bool bHasSun = false, bSunHeld = false;
	double Sky[7] = {}, SkyBefore[7] = {}; // the sliders of the weather: fog, rain, clouds, wet, snow, snow cover, season; each 0 to 1
	bool bSkyHeld = false;
	rs_wind Air{}, AirBefore{}; // the sliders of the wind
	bool bAirHeld = false;
	enum class EPart { Weather, Temperature, Wind } Tab = EPart::Weather; // of the surroundings, that is shown
	FString SkyNow;
	TSharedPtr<class SUniformGridPanel> SkyButtons, CloudButtons;
	TArray<FString> CloudsNow;
	bool bCloudsAuto = true, bCloudKinds = false; // whether the weather chooses them; whether the list is open
	/** The sliders of the temperature: at the ground, less per kilometre, half of day less night, hour, humidity. */
	double Warmth[5] = {}, DayLength = 86400;
	bool bWarmthHeld = false, bWarmthGiven = false, bSunMoves = false;
	FString WarmthBefore;
	double NextLook = 0;
	TArray<FString> Winds; // measured ones
	TSharedPtr<class SVerticalBox> WindRows;
	FRobosimEditor::EDialog LastDialog = FRobosimEditor::EDialog::None;
	double Values[6] = {}; // x y z in metres, roll pitch yaw in degrees
	bool bHasValues = false;
	TArray<rs_id> ShownJoints;
	using FSetting = TSharedPtr<FRobosimEditor::FSetting>;
	TArray<FSetting> ShownSettings; // those without a path are headings
	TArray<FSetting> LastSettings;
	FString WantedSettings;
	TSharedPtr<SListView<FSetting>> SettingRows;
	TSharedPtr<class SVerticalBox> JointRows;
	int32 Typed = -1; // the number that is being edited
	double FrameMs = 0;
	TSharedPtr<STileView<FAsset>> AssetTiles;
	TSharedPtr<class SUniformGridPanel> GroupTiles;
	FString Category, WantedAsset; // empty: the groups are shown
	int32 NumAssets = -1;
	/** The rows of the tree beside the settings: all, the model, its live groups, its parts. */
	struct FBranch { FString Key, Name, Icon, Detail; int32 Depth = 0; };
	using FBranch_ = TSharedPtr<FBranch>;
	TArray<FBranch_> Branches;
	TSharedPtr<SListView<FBranch_>> BranchRows;
	FString LastPart = TEXT("\n");
	TArray<FSetting_> LastForm;
	bool bAdding = false; // the kinds of parts are shown
	TSharedPtr<class SWrapBox> KindTiles;
	TSharedPtr<SEditableTextBox> ModelNameBox;
	// The start screen
	TSharedPtr<class SWrapBox> WorldTiles, VehicleTiles;
	FString HomeWorld, HomeVehicle, HomeLink, HomeSky, HomePhysics;
	bool bHomeListed = false;
	int32 NumPacks = 0, PacksVersion = 0;
	TSharedPtr<class SVerticalBox> PackRows;
	TSharedRef<SWidget> PacksBox();
	TSharedRef<SWidget> PackState(const FString& Name);
	void ListPacks();
	// Pushes and messages
	double PushValues[7] = {0, 0, 10, 0, 0, 0, 0.5}; // force, torque, seconds
	bool bPushOwn = false;
	TSharedPtr<SEditableTextBox> TopicBox, TypeBox;
	TSharedPtr<class SMultiLineEditableTextBox> MessageBox;
	double RepeatEvery = 0, NextRepeat = 0;
	TArray<TSharedPtr<FRobosimViews::FTopic>> Topics;
	TArray<TSharedPtr<FRobosimViews::FView>> Views;
	TSharedPtr<SListView<TSharedPtr<FRobosimViews::FTopic>>> TopicRows;
	TSharedPtr<class SHorizontalBox> Cards;
	TSharedPtr<SListView<FName_>> ModelList, FileList;
	TSharedPtr<SEditableTextBox> PathBox, FindSettingBox;
};
