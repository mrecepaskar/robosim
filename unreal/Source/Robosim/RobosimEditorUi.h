#pragma once

#include "CoreMinimal.h"
#include "Input/DragAndDrop.h"
#include "RobosimEditor.h"
#include "Widgets/SCompoundWidget.h"
#include "Widgets/Views/SListView.h"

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
	TSharedRef<SWidget> Toolbar();
	TSharedRef<SWidget> LibraryPanel();
	TSharedRef<SWidget> TopicList();
	TSharedRef<SWidget> Card(TSharedPtr<FRobosimViews::FView> View);
	TSharedRef<SWidget> ScenePanel();
	TSharedRef<SWidget> Details();
	TSharedRef<SWidget> HandsCard();
	TSharedRef<SWidget> SettingsBox();
	void ListSettings(); // those that contain the wanted words
	TSharedRef<SWidget> SunCard();
	TSharedRef<SWidget> WeatherCard();
	TSharedRef<SWidget> WindCard();
	TSharedRef<SWidget> TemperatureCard();
	TSharedRef<SWidget> EnvironmentTabs();
	void ListSkies();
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
	double Sky[6] = {}, SkyBefore[6] = {}; // the sliders of the weather: fog, rain, clouds, wet, snow, snow cover; each 0 to 1
	bool bSkyHeld = false;
	rs_wind Air{}, AirBefore{}; // the sliders of the wind
	bool bAirHeld = false;
	enum class EPart { Weather, Temperature, Wind } Tab = EPart::Weather; // of the surroundings, that is shown
	FString SkyNow;
	TSharedPtr<class SUniformGridPanel> SkyButtons;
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
	TSharedPtr<SListView<FAsset>> AssetList;
	TArray<TSharedPtr<FRobosimViews::FTopic>> Topics;
	TArray<TSharedPtr<FRobosimViews::FView>> Views;
	TSharedPtr<SListView<TSharedPtr<FRobosimViews::FTopic>>> TopicRows;
	TSharedPtr<class SHorizontalBox> Cards;
	TSharedPtr<SListView<FName_>> ModelList, FileList;
	TSharedPtr<SEditableTextBox> PathBox, FindSettingBox;
};
