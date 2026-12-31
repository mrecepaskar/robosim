#pragma once

#include "CoreMinimal.h"
#include "InputCoreTypes.h"
#include "RobosimViews.h"
#include "RobosimHands.h"
#include "RobosimInsight.h"
#include "RobosimWorld.h"

class FRobosimRemote;
class FRobosimScript;
class SRobosimEditor;

/**
 * The world editor: selection, handles, undo, library and files. The widgets in
 * RobosimEditorUi.cpp only show this state and pass input on. Models are known by
 * name here, because an undone removal brings a model back under a new id.
 */
class FRobosimEditor : public TSharedFromThis<FRobosimEditor>
{
public:
	static TSharedPtr<FRobosimEditor> Create(ARobosimWorld& Robots);
	~FRobosimEditor();
	void Tick(float DeltaSeconds);

	enum class EMode { Move, Turn };
	enum class EHandle { None, X, Y, Z, Ground };
	enum class EDialog { None, Open, Save };

	// Library
	struct FAsset
	{
		FString Name, Group, Source;
		FString Title, Picture, About; // Picture: a file, may be empty
		bool bFlies = false; // PX4 knows it
		int32 Place = 1000; // within its group; those without one go by the title
		bool bWings = false;
	};
	const TArray<TSharedPtr<FAsset>>& Library() const { return Assets; }
	TSharedPtr<FAsset> AssetOf(const FString& Model) const; // that a model in the world was made of, by its name
	TArray<FString> Worlds() const;

	// The start screen
	bool bHome = false;
	struct FWorldCard { FString File, Title, About, Picture; bool bOwn = false; int32 Place = 100; };
	TArray<FWorldCard> WorldCards() const;

	// Add-ons, RobosimPacks.cpp: what config/packs.json lists, and how far api/robosim_packs.py is with it
	enum class EPack : uint8 { Away, Coming, Here, Old };
	struct FPack { FString Name, Title, About, Picture, Sum, Error; double Size = 0, Share = 0, Coming = 0; /* bytes, with what it needs */ TArray<FString> Needs, Worlds; EPack State = EPack::Away; };
	TArray<FPack> Packs;
	bool bPacks = false; // their list is open
	int32 PacksVersion = 0; // grows when one came or went
	const FPack* PackOf(const FString& Name) const { return Packs.FindByPredicate([&](const FPack& P) { return P.Name == Name; }); }
	double PackDownload(const FString& Name) const; // bytes, with those that it needs and that are not here
	/** "add" or "remove". */
	void Pack(const TCHAR* What, const FString& Name);
	/** Opens a world, if it is another one, and starts PX4 for a vehicle in it. */
	void Start(const FString& File, const FString& Vehicle, const FString& Datalink, const FString& Sky, const FString& Physics);
	/** The engine asked for by ROBOSIM_PHYSICS; empty: the usual one. */
	static FString Physics() { return FPlatformMisc::GetEnvironmentVariable(TEXT("ROBOSIM_PHYSICS")); }

	// Flying: the launcher starts a PX4 for a vehicle, and `robosim do` tells it what to do
	struct FFlight { FString Vehicle, Said; FProcHandle Process; void* Pipe = nullptr; bool bReady = false; bool bAsked = false; };
	bool CanFly() const { return !Launcher.IsEmpty(); }
	/** `Model` stands in the world already, or else a new one comes to `At`. */
	void Fly(const FString& Vehicle, const FString& Model, const TOptional<FTransform>& At, const FString& Datalink = FString());
	const FFlight* FlightOf(const FString& Model) const { const TSharedPtr<FFlight>* F = Flights.Find(Model); return F ? F->Get() : nullptr; }
	void StopFlight(const FString& Model);
	/** A tool of api/robosim_mcp.py with its arguments, for the selected vehicle; says the answer. */
	void Do(const FString& Words, const FString& Shown = FString()); // Shown: what is said instead of long words
	bool IsDoing() const { return Doing.IsValid(); }
	bool bFlyTo = false; // the next click in the picture or on the map says where the selected vehicle flies
	void FlyTo(const FVector& Point);

	// Missions: points drawn on the map or in the picture, for each vehicle its own
	struct FStop { FVector At; double Ground = 0; double Height() const { return (At.Z - Ground) / 100; } }; // cm; Ground: what is below it
	struct FPlan { TArray<FStop> Stops; double Speed = 0; bool bLand = true; }; // Speed 0: PX4's own
	TMap<FString, FPlan> Plans;
	FString Planning; // whose is being drawn; empty: nobody's
	double PlanHeight = 10; // of the next point, metres above what is clicked
	int32 PlanHeld = INDEX_NONE; // the point in the hand
	void PlanMission(); // begins, or ends
	FPlan* PlanNow() { return Planning.IsEmpty() ? nullptr : Plans.Find(Planning); }
	/** Points on a screen, map or picture, in its units. */
	using FToScreen = TFunctionRef<bool(const FVector& Point, FVector2D& Out)>;
	int32 PlanAt(FToScreen ToScreen, const FVector2D& Mouse) const; // the point there, or none
	/** Takes the point under the mouse in the hand, or puts one in: into the line under the mouse, or at the end. */
	void PlanPress(FToScreen ToScreen, const FVector2D& Mouse, const FVector& Ground);
	void PlanMove(const FVector& Ground); // the one in the hand
	void PlanRaise(int32 Stop, double Steps); // or, with none, the height of the next one
	void PlanRemove(int32 Stop);
	static double PlanLength(const FPlan& Plan); // metres
	void FlyPlans(bool bAll);
	FString PlanFile() const; // a scenario for `robosim test`
	void SavePlans();
	void LoadPlans();

	// Walls
	enum class EDraw { None, Walls, Door, Window };
	EDraw Drawing = EDraw::None;
	TArray<FVector> Corners;
	TOptional<FVector> Aim; // where the next corner would be
	double WallHeight = 2.6, OpeningWidth[2] = {0.9, 1.2}; // metres; of doors and windows
	void Draw(EDraw What); // begins, or ends when it is this already
	/** The corner that is meant: walls near a right angle to the last one take it, and lengths are full decimetres. */
	FVector Straight(const FVector& Point) const;
	void DrawAt(const FVector& Point, bool bFirstAgain);
	void EndWalls(bool bClosed);
	void Cut(const FVector& Point); // a door or window into the selected walls, or the one there away
	FString WallsRead; // the words that a model of walls was made of, a moment after ReadWalls
	void ReadWalls(const FString& Model);

	// Agents that work here through api/robosim_mcp.py
	struct FAgentCall { FString Time, State, Tool, Given, Answer; };
	TArray<FAgentCall> Agent; // the last ones
	bool bAgentStopped = false;
	FString AgentHidden; // the box is closed until something newer comes
	void StopAgent(bool bStop);

	// What is drawn over the picture
	struct FShow { bool bCollisions = false, bNames = false, bGrid = false, bTrail = false, bWind = false, bRadio = false; };
	FShow Show;
	TMap<FString, TArray<FVector>> Trails;
	/** Of the trail of this model: each its own while there are several. */
	FLinearColor TrailColor(const FString& Name) const;
	bool bPlays = false; // a recording: nobody flies here, so whatever moves gets its trail
	FString PlaysOf;
	TMap<FString, FVector> FirstSeen;
	struct FRadioLink { FString From, To; FVector A, B; double Distance = 0, Power = 0, Margin = 0, Loss = 0, Blocked = 0; };
	TArray<FRadioLink> Links; // read while they are shown
	/** Opened panels. */
	bool bMenu = false, bHelp = false, bPublish = false, bMap = false;
	TOptional<FVector2D> Context; // where the menu of a model is open, fractions of the picture
	FString ContextOf;
	void OpenContext(const FVector2D& At);
	FVector ContextPoint = FVector::ZeroVector;

	// State
	ARobosimWorld* World() const { return Robots.Get(); }
	FString Selected; // the handles stand at this one
	TArray<FString> Others; // selected as well
	TArray<FString> Selection() const; // all of them
	bool IsSelected(const FString& Name) const { return Selected == Name || Others.Contains(Name); }
	void Select(const FString& Name, bool bToggle = false); // toggling keeps the rest
	EMode Mode = EMode::Move;
	EHandle Hover = EHandle::None, Grabbed = EHandle::None;
	EDialog Dialog = EDialog::None;
	FString Message;
	bool bError = false;
	/** The left panel shows the topics in the place of the library. */
	bool bTopics = false;
	FRobosimViews& Views() const { return *Topics; }
	void ToggleView(const FString& Topic);
	/** The corners of what the camera of an open view sees, some metres before it, after the place of the camera itself; or nothing. */
	TArray<FVector> Sight(const FRobosimViews::FView& View) const;
	/** Which camera sends this topic, or nothing. */
	FString CameraOf(const FString& Topic) const;
	/** Starts or ends a film of what the camera of a view sees, in ~/robosim/videos. */
	void ToggleRecording(FRobosimViews::FView& View);
	/** Tells where players find the camera, and starts the server when there is none. */
	void ShowAddress(const FRobosimViews::FView& View);
	bool bSound = true;
	void ToggleSound();
	void SaveCurves(const FString& Topic);
	/** Starts or ends keeping what the cameras see for training, in ~/robosim/datasets. */
	void ToggleCollect();
	/** Pictures kept so far; negative when none are being kept. */
	int64 Collected() const;
	bool HasChanges() const { return State() != SavedState; }
	bool CanUndo() const { return Done.Num() > 0; }
	bool CanRedo() const { return Undone.Num() > 0; }
	bool Pose(const FString& Name, FTransform& Out) const;
	FString SavePath() const;

	// Commands
	void Add(const FAsset& Asset, const FVector& Point);
	void AddInView(const FAsset& Asset);
	void Remove();
	void Duplicate();
	void MoveTo(const FTransform& To); // the selected model and the others with it, with undo
	/** Size, colour and lamps of the selected models. They are made anew, so joints start over. */
	void Change(const rs_change& What, const FString& Label);
	bool HasLamps() const; // among the selected
	/** What can be set in the first selected model, for a panel; changes are made together. */
	struct FSetting { FString Path, Group, Name, Value, About, New, Label; // Label: what it is called in the form of one part
		 bool Changed() const { return New != Value; } };
	TArray<TSharedPtr<FSetting>> Settings;
	FString SettingsOf; // the panel is open while this names a model
	void OpenSettings(const FString& Name = FString()); // or of this model
	void ApplySettings();
	void CloseSettings() { SettingsOf.Reset(), Settings.Reset(), Parts.Reset(), Part.Reset(), Form.Reset(); }
	/** The model taken apart. */
	struct FPart { FString Path, Kind, Name, Detail; int32 Parent = -1, Depth = 0; };
	TArray<TSharedPtr<FPart>> Parts;
	FString Part; // the chosen one: its path, "*" for the model itself, "!Now: ..." for what is set while it runs, or nothing: all settings
	TArray<TSharedPtr<FSetting>> Form; // of the chosen part; what is in Settings as well is the same there
	void ChoosePart(const FString& Path);
	const FPart* ChosenPart() const;
	/** `What` is one of PartKinds; it goes into the chosen part or the link of it. */
	void AddPart(const FString& What);
	struct FPartKind { FString Name, Icon, Group; };
	static const TArray<FPartKind>& PartKinds();
	void RemovePart();
	void CopyPart();
	/** Keeps the model with its changes in ~/robosim/models, for the library. */
	void SaveModel(const FString& Name);
	/** Where the sun stands, in degrees: its height and its direction from x to y. */
	bool SunAngles(double& Height, double& Direction) const;
	void TurnSun(double Height, double Direction); // without undo, for every small move of a slider
	rs_weather GetWeather() const { return Robots.IsValid() ? Robots->GetWeather() : rs_weather{}; }
	void ChangeWeather(const rs_weather& To); // without undo
	void WeatherChanged(const rs_weather& From, const rs_weather& To); // remembers the whole move
	rs_wind GetWind() const { return Robots.IsValid() ? Robots->GetWind() : rs_wind{}; }
	void ChangeWind(const rs_wind& To); // without undo
	void WindChanged(const rs_wind& From, const rs_wind& To); // remembers the whole move
	void Gust(double Strength, double Duration); // one, now
	/** A named state of the sky, "partly_cloudy"; the core knows them. With undo. */
	void SetSky(const FString& Name);
	/** All kinds of clouds; which of them are there; whether the weather chooses them. */
	TArray<FString> Clouds(TArray<FString>& There, bool& bAuto) const;
	/** Adds this kind, or takes it away; without a name the weather chooses again. */
	void ToggleCloud(const FString& Kind);
	TArray<FString> Skies(FString* Which = nullptr) const;
	/** Settings as words, see rs_tell; says what is wrong. */
	FString Tell(const char* What, const FString& Words = FString());
	void Told(const char* What, const FString& From, const FString& To, const FString& Label); // remembers a change made by Tell
	static TArray<FString> WindRecords(); // names of measured winds, as rs_wind takes them
	void SunTurned(double FromHeight, double FromDirection, double Height, double Direction); // remembers the whole move
	void Undo();
	void Redo();
	void TogglePause();
	void StepOnce(int32 Steps = 1);
	void Reset(); // everything back to the start
	/** Lines the selected models up with the first one. How: -1 their lower ends, 0 their middles, 1 their upper ends. */
	void Align(int32 Along, int32 How);
	void ToGround(); // sets each down on what is below it
	void Copy();
	void Paste();
	bool CanPaste() const { return Copied.IsValid(); }
	/** Newtons and newton metres on the selected model. */
	void Push(const FVector& Force, const FVector& Torque, double Seconds, bool bOwnFrame);
	void Publish(const FString& Topic, const FString& Type, const FString& Text);
	/** The place on Earth of a point, when the world has one. */
	bool OnEarth(const FVector& Point, double& Latitude, double& Longitude) const;
	void Focus();
	/** The model that the camera goes along with; empty: none. */
	FString Followed;
	void GoWith(const FString& Model); // or with nobody
	void ToggleFollow();
	/** Looks at the selection, or at the whole world, from above, the front or the side. */
	enum class ESide { Above, Front, Side };
	void LookFrom(ESide Side);
	/** Keeps the picture, without the panels, in ~/robosim/pictures. */
	void TakePicture();
	/** While it measures, clicks set the two ends of a line. */
	bool bMeasuring = false;
	TArray<FVector> Measured;
	/** While the way of a vehicle is drawn: its name, and the places clicked so far. */
	FString Routing;
	TArray<FVector> Drawn;
	/** The way of the selected vehicle, read twice a second. */
	TArray<FVector> Route;
	bool bRouteCloses = false;
	bool CanDrive() const { return Hands.Kind() == RS_DRIVE_GROUND; }
	void DrawRoute(); // begins, or ends with what is drawn
	void EndRoute(bool bLoop);
	void StopRoute();
	/** How fast the time goes: 0 as the world asks for, below 0 as fast as it can. */
	double Pace = 0;
	void NextPace();
	void Save(const FString& Path);
	void SaveOrAsk();
	void Open(const FString& Path);
	void Say(const FString& Text, bool bIsError = false);
	/** Keyboard shortcuts; false when the key means nothing here. */
	bool Key(const FKey& Key, bool bCtrl, bool bShift);

	// The picture. Points on it are fractions of its size, 0,0 at the top left.
	bool Project(const FVector& Point, FVector2D& Out) const;
	bool PointUnder(const FVector2D& At, FVector& Out) const; // where a dropped model lands
	/** The corners of a handle on the screen, and its end point. */
	TArray<FVector> HandleLine(EHandle Handle) const;
	static FVector Axis(EHandle Handle);

	// Mouse. Aspect turns fractions into pixels.
	void Moved(const FVector2D& At, const FVector2D& Size, bool bSnap);
	bool Pressed(const FVector2D& At, const FVector2D& Size, bool bToggle = false);
	void Released();
	bool bLooking = false;
	void Look(const FVector2D& Pixels);
	void Pan(const FVector2D& Pixels);
	void Dolly(double Steps);
	TSet<FKey> Held;

	/** Driving, joints and pulling, while the world runs. */
	FRobosimHands Hands;
	FString RouteWords() const; // what brings the way of the selected vehicle back
	void ReadRoute();
	double RouteRead = 0;
	FRobosimInsight Insight;
	void Ray(const FVector2D& At, FVector& Origin, FVector& Direction) const;
	bool Grab(const FVector2D& At);

	const FVector& EyePlace() const { return Eye; }

	TOptional<FVector> DropPoint; // shown while a model is dragged in

private:
	/** What can be set while the model runs: its cameras, the faults of its sensors, its battery and its sound. */
	void AddLiveSettings(const FString& Model);
	void ReadSights();
	void ReadAgent();
	double AgentRead = 0;
	void TellAll(const TArray<TPair<FString, FString>>& Words);
	friend class FRobosimScript;
	struct FChange { FString Label; TFunction<void()> Undo, Redo; int32 Id = 0; };
	void Did(const FString& Label, TFunction<void()> Undo, TFunction<void()> Redo);
	int32 State() const { return Done.Num() ? Done.Last().Id : 0; }
	void Edit(ARobosimWorld::FEdit What, TFunction<void()> Then = nullptr); // says so when it fails
	/** Models with all that is needed to bring them back. */
	struct FKept { FString Name, Sdf; FTransform At; };
	using FKeptList = TSharedRef<TArray<FKept>, ESPMode::ThreadSafe>;
	using FKeptListPtr = TSharedPtr<TArray<FKept>, ESPMode::ThreadSafe>;
	FKeptList Keep() const; // the selected ones, the texts still empty
	/** Gives every selected model, or only the first, the text that `How` makes of its own; an error in its char array ends all. */
	using FRewrite = TFunction<TArray<char>(const FRobosimApi& Api, const char* Sdf, char (&Error)[512])>;
	void Rewrite(FKeptList Old, FRewrite How, const FString& Label, TFunction<void()> Then = nullptr);
	static FString ReadTexts(const FRobosimApi& Api, rs_world* W, TArray<FKept>& Models);
	void Spawn(FKeptList Models, TFunction<void()> Then = nullptr); // fills in the names they get
	void Remove(FKeptList Models);
	void Replace(FKeptList Models); // by the same with other texts, where they are now
	using FPoses = TArray<TPair<FString, FTransform>>;
	FPoses Together(const FTransform& From, const FTransform& To) const; // the selection when its first model moves so
	void SetPoses(const FPoses& To);
	FPoses Carried() const;
	void SetSun(double Height, double Direction);
	void SetWeather(const rs_weather& To);
	void SetWind(const rs_wind& To);
	double HandleSize() const;
	EHandle HandleAt(const FVector2D& At, const FVector2D& Size) const;
	bool OnHandle(const FVector2D& At, FVector& Out) const; // the mouse on the grabbed axis or plane
	void FindAssets();
	void TickTools(float DeltaSeconds);
	void ReadPacks();
	void TickPacks();
	double PacksRead = 0;
	bool bPacksChanged = false;
	void ReadLinks();
	void OpenedAnother(const FString& Path);
	void LookAtWorld(); // from the place that worlds.json has for it
	bool bLookAtWorld = false;
	FString Launcher; // the program robosim, when this window was started by it
	TMap<FString, TSharedPtr<FFlight>> Flights; // by the model
	FProcHandle Doing;
	void* DoingPipe = nullptr;
	FString DoingSaid, DoingWhat;
	double ReadAgain = 0; // when the window of a model reads it again, after an undo
	double ToolsRead = 0, LinksRead = 0, TrailRead = 0;
	struct FLater { FString Vehicle, Datalink, Sky; double Since = 0; };
	TOptional<FLater> Later; // when the world is open
	FKeptListPtr Copied;
	void ReadParts(const TSharedRef<TArray<rs_part>, ESPMode::ThreadSafe>& Found);

	TWeakObjectPtr<ARobosimWorld> Robots;
	FString CollectFolder; // empty: not collecting
	TSharedPtr<SRobosimEditor> Widget;
	TUniquePtr<FRobosimScript> Script;
	TUniquePtr<FRobosimRemote> Remote;
	TUniquePtr<FRobosimViews> Topics;
	TArray<TSharedPtr<FAsset>> Assets;
	TArray<FChange> Done, Undone;
	int32 SavedState = 0, LastId = 0;
	FString SavedPath;
	double MessageUntil = 0, AllThere = 0;

	FMatrix ViewProjection = FMatrix::Identity, Inverse = FMatrix::Identity;
	FVector Eye = FVector::ZeroVector;
	double Speed = 600; // cm/s

	// While a handle is dragged
	FTransform Before, Now;
	FPoses AllBefore;
	FVector FollowedAt = FVector::ZeroVector;
	bool bSunUnderWay = false, bWeatherUnderWay = false, bWindUnderWay = false;
	FVector GrabPoint = FVector::ZeroVector;
	bool bResume = false, bPoseUnderWay = false, bPoseWaiting = false;
};
