#include "RobosimWeather.h"

#include "RobosimWorld.h"

#include "Async/Async.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "Engine/SkyLight.h"
#include "Components/VolumetricCloudComponent.h"
#include "Engine/PostProcessVolume.h"
#include "Engine/StaticMesh.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/VolumeTexture.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "ImageCore.h"
#include "ImageUtils.h"
#include "MaterialShared.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialParameterCollection.h"
#include "Materials/MaterialParameterCollectionInstance.h"
#include "MeshDescription.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "RenderingThread.h"
#include "StaticMeshAttributes.h"
#include "TextureResource.h"

namespace
{
	constexpr int32 MapPoints = 320; // as in make_materials.py
	constexpr double MapStep = 0.5;  // metres
	constexpr double MapSize = MapPoints * MapStep;
	constexpr double Shutter = 0.01;  // seconds a drop draws its line, for a camera on a grey day
	constexpr double Lap = 1600;      // metres, a multiple of each box of drops in make_materials.py
	constexpr double HeavyRain = 50;  // mm/h
	constexpr double HeavySnow = 6;   // of water, all flakes

	/** The highest (or lowest) value within `Reach` points of each one. */
	void Spread(TArray<float>& Map, int32 Reach, bool bHighest)
	{
		TArray<float> Old;
		for (const int32 Step : {1, MapPoints}) // along rows, then along columns
		{
			Old = Map;
			for (int32 I = 0; I < Map.Num(); ++I)
			{
				const int32 At = Step == 1 ? I % MapPoints : I / MapPoints;
				for (int32 K = FMath::Max(-Reach, -At); K <= FMath::Min(Reach, MapPoints - 1 - At); ++K)
					Map[I] = bHighest ? FMath::Max(Map[I], Old[I + K * Step]) : FMath::Min(Map[I], Old[I + K * Step]);
			}
		}
	}

	template <typename T> T* Load(const TCHAR* Path) { return LoadObject<T>(nullptr, Path); }

	/** What a kind of cloud looks like, besides its map and what the core tells: see CLOUDS in make_materials.py. */
	struct FCloudLook
	{
		const TCHAR* Kind; // the names that begin so
		float Fray, Fine, Rim = 0; // how much the turbulence that the file does not hold moves the edge, and metres after which that repeats; for ice: ranks at the edge, ring around the sun; how much sooner it melts above and below than in the middle
	};
	const FCloudLook& LookOf(const FString& Kind)
	{
		static const FCloudLook Looks[] = {
			{TEXT("cumulonimbus"), 0.13f, 1500},
			{TEXT("stratocumulus_cells"), 0.05f, 1500},
			{TEXT("cumulus_congestus"), 0.1f, 900},
			{TEXT("cumulus_fractus"), 0.2f, 450, 0.25f},
			{TEXT("altocumulus_lenticularis"), 0.02f, 900},
			{TEXT("altocumulus_castellanus"), 0.05f, 350},
			{TEXT("altocumulus"), 0.11f, 300, 0.4f},
			{TEXT("altostratus"), 0.08f, 1500},
			{TEXT("nimbostratus"), 0.12f, 1100},
			{TEXT("cirrostratus"), 0.1f, 1},
			{TEXT("cirrocumulus"), 0.6f, 0},
			{TEXT("cirr"), 0.25f, 0.25f},
			{TEXT("contrails"), 0.25f, 0.25f},
			{TEXT("stratus"), 0.13f, 600, 1.f},
			{TEXT("strat"), 0.045f, 700, 0.25f},
			{TEXT("cumulus_mediocris"), 0.075f, 500},
			{TEXT(""), 0.075f, 500, 0.25f}};
		const FCloudLook* L = Looks;
		while (*L->Kind && !Kind.StartsWith(L->Kind)) ++L;
		return *L;
	}

	/** assets/skies/KIND.png beside any folder of models; without it that of a relative which has one. */
	FString CloudFile(const FString& Kind)
	{
		static TMap<FString, FString> Files;
		static TMap<FString, double> Again; // an add-on may bring the right one while the program runs
		FString* File = Files.Find(Kind);
		if (double* Then = Again.Find(Kind); File && Then && FPlatformTime::Seconds() > *Then) File = nullptr;
		if (!File)
		{
			TArray<FString> Folders, Names = {Kind};
			FPlatformMisc::GetEnvironmentVariable(TEXT("GZ_SIM_RESOURCE_PATH")).ParseIntoArray(Folders, TEXT(":"));
			Folders.Add(FPaths::ProjectDir() / TEXT("../assets/models"));
			for (const TCHAR* Other : {TEXT("cumulus_mediocris"), TEXT("stratocumulus"), TEXT("stratus"), TEXT("altocumulus"), TEXT("cirrus_fibratus")})
				if (Kind.Left(6) == FString(Other).Left(6)) Names.Add(Other);
			Names.Add(Kind.StartsWith(TEXT("cirr")) || Kind == TEXT("contrails") ? TEXT("cirrus_fibratus") : TEXT("stratocumulus"));
			File = &Files.Add(Kind);
			for (const FString& Name : Names)
				for (const FString& Folder : Folders)
					if (const FString Path = FPaths::GetPath(Folder) / TEXT("skies") / Name + TEXT(".png"); File->IsEmpty() && FPaths::FileExists(Path)) *File = Path;
			const bool bFirst = !Again.Contains(Kind);
			if (File->EndsWith(TEXT("/") + Kind + TEXT(".png"))) Again.Remove(Kind);
			else Again.Add(Kind, FPlatformTime::Seconds() + 3);
			if (!bFirst) {}
			else if (File->IsEmpty()) { ROBOSIM_LOG(Warning, TEXT("There is no map for the cloud %s"), *Kind); }
			else if (!File->EndsWith(TEXT("/") + Kind + TEXT(".png"))) { ROBOSIM_LOG(Display, TEXT("The cloud %s is drawn like %s: get the add-on skies"), *Kind, *FPaths::GetBaseFilename(*File)); }
		}
		return *File;
	}
}

FRobosimWeather::FRobosimWeather(ARobosimWorld& InOwner, const FRobosimApi& InApi) : Owner(InOwner), Api(InApi)
{
	Values = Load<UMaterialParameterCollection>(TEXT("/Game/Robosim/Weather.Weather"));
	Cover = Load<UTextureRenderTarget2D>(TEXT("/Game/Robosim/T_Cover.T_Cover"));
	for (TActorIterator<AVolumetricCloud> It(Owner.GetWorld()); It; ++It) Clouds = It->FindComponentByClass<UVolumetricCloudComponent>();
	for (TActorIterator<ASkyAtmosphere> It(Owner.GetWorld()); It; ++It) Haze = It->FindComponentByClass<USkyAtmosphereComponent>();
	for (TActorIterator<APostProcessVolume> It(Owner.GetWorld()); It; ++It) Look = *It;
	if (Clouds)
	{
		CloudLook = UMaterialInstanceDynamic::Create(Load<UMaterialInterface>(TEXT("/Game/Robosim/M_Clouds.M_Clouds")), &Owner);
		Clouds->SetMaterial(CloudLook);
		Clouds->SetVisibility(false);
		// For trying another light: -RobosimClouds="Again=0.6 Deep=0.2".
		if (FString Tries; FParse::Value(FCommandLine::Get(), TEXT("RobosimClouds="), Tries))
		{
			TArray<FString> Words;
			Tries.ParseIntoArrayWS(Words);
			for (const FString& Word : Words)
				if (FString Key, Value; Word.Split(TEXT("="), &Key, &Value)) CloudLook->SetScalarParameterValue(*Key, FCString::Atof(*Value)), Tried.Add(Key, FCString::Atof(*Value));
		}
	}
	for (TActorIterator<ASkyLight> It(Owner.GetWorld()); It; ++It) Ambient = It->GetLightComponent();
	if (Haze)
	{
		// Unreal's air holds hardly any dust, its optical depth is 0.005. Over land it is 0.1 to 0.2 on a fair day, so clouds and hills far away pale in it.
		Haze->SetMieScatteringScale(TryOr(TEXT("Mie"), 0.045f));
		Haze->SetMieAbsorptionScale(TryOr(TEXT("Mie"), 0.045f) * 0.08f);
		Haze->SetMieAnisotropy(TryOr(TEXT("MieG"), 0.75f));
	}
}

FRobosimWeather::~FRobosimWeather() { Finish(); }

void FRobosimWeather::Flash(double Luminance)
{
	const FLinearColor Light = FLinearColor(0.75f, 0.82f, 1.f) * float(Luminance) + FLinearColor(0.92f, 0.96f, 1.f) * float(Sunlit);
	if (!Fog || Light.Equals(InFog, FMath::Max(0.01f * Light.B, 0.001f))) return;
	Fog->SetFogInscatteringColor(Light);
	InFog = Light;
}

float FRobosimWeather::TryOr(const TCHAR* Name, float Usual) const
{
	const float* Value = Tried.Find(Name);
	return Value ? *Value : Usual;
}

float FRobosimWeather::Bias() const { return Look ? Look->Settings.AutoExposureBias : 0; }

void FRobosimWeather::Finish()
{
	if (Making.IsValid()) Making.Wait();
	Making.Reset();
	MapVersion = 0;
}

void FRobosimWeather::AddReferencedObjects(FReferenceCollector& Collector)
{
	Collector.AddReferencedObject(Values);
	Collector.AddReferencedObject(Cover);
	Collector.AddReferencedObject(Fog);
	Collector.AddReferencedObject(Clouds);
	Collector.AddReferencedObject(CloudLook);
	Collector.AddReferencedObject(RainMap);
	for (auto& [Name, Cloud] : Volumes) Collector.AddReferencedObject(Cloud.Order), Collector.AddReferencedObject(Cloud.Water);
	Collector.AddReferencedObject(IceLook);
	Collector.AddReferencedObject(Dome);
	Collector.AddReferencedObject(Rain);
	Collector.AddReferencedObject(Snow);
	Collector.AddReferencedObject(Look);
}

void FRobosimWeather::Tick(const rs_world* World, uint64 SceneVersion, const FVector& Eye, UDirectionalLightComponent* Sun, int64 Moment)
{
	rs_environment Now;
	Api.rs_get_environment(World, &Now);
	if (FilmSeason > 0) Now.weather.season = FilmSeason;
	// What droplets throw to all sides of the sun's light that comes through the clouds; twice, because it is
	// scattered more than once and mostly forward.
	const double Height = Sun ? -Sun->GetForwardVector().Z : 0;
	if (Look)
	{
		// By day some light strays within every lens: its blacks are dark grey, in five of six real drone films 0.3 to 3 % of a picture is below L* 8.
		Look->Settings.bOverride_ColorOffsetShadows = true;
		// Leaves in the shade are green in the pictures of real drones, also below a sky without a cloud.
		const double Blue = FMath::Square(1 - FMath::Clamp(double(Now.weather.clouds) / 0.25, 0.0, 1.0)) * FMath::SmoothStep(0.0, 0.15, double(Height));
		Look->Settings.ColorOffsetShadows = FVector4(0, 0, -0.004 * Blue, 0.015 * FMath::SmoothStep(0.0, 0.15, double(Height)));
	}
	if (Look) Look->Settings.bOverride_AutoExposureBiasCurve = Height > 0.12 && Now.weather.clouds < 0.7; // below closed clouds an open field is as dim as a sunny wood
	Sunlit = Height <= 0 ? 0 : Sun->Intensity * FMath::Exp(-0.15 / FMath::Max(Height, 0.02)) * (1 - 0.95 * Now.weather.clouds) * (1 + 1.5 * FMath::Square(1 - double(Now.weather.clouds))) / (2 * UE_DOUBLE_PI);
	if (FMemory::Memcmp(&Now.weather, &Shown, sizeof Shown) != 0 || bByHeight != bool(Now.temperature_given)) Show(Now, Sun);
	Blow(Now, Moment);
	Drift(World, Now, Eye, Moment);
	if (Now.shower >= 0 || bShowers)
	{
		// The haze of the rain is that of the place where somebody looks from. There is one for all pictures: that of a robot's camera, if one is at work.
		bShowers = Now.shower >= 0;
		const FVector Place = Moment - WatchedAt < 1'000'000'000 && Moment >= WatchedAt ? Watched : Eye;
		rs_air Here;
		const double At[3] = {Place.X / 100, -Place.Y / 100, Place.Z / 100};
		Api.rs_air_at(World, At, &Here);
		Mist(bShowers ? Here.extinction : Now.extinction);
		Expose(bShowers ? Here.rain : Shown.rain, bShowers ? Here.extinction : Now.extinction);
	}
	// Seen from above clouds are as snow to a camera: white by day, 190 to 200 of 255 in films of drones, and not grey.
	if (Look) Look->Settings.AutoExposureBias = Exposed - TryOr(TEXT("Threat"), 1.f) * Threat + TryOr(TEXT("Snowy"), 1.3f) * FMath::Square(Under) * FMath::SmoothStep(0.1, 0.45, Height);
	if (Clouds) Clouds->SetShadowViewSampleCountScale(Height < 0.35 ? 2 : 1); // else a low sun draws facets on their undersides
	if (Shown.rain > 0 || Shown.snow > 0)
	{
		if (UMaterialParameterCollectionInstance* Set = Values ? Owner.GetWorld()->GetParameterCollectionInstance(Values) : nullptr)
		{
			const double Time = FMath::Fmod(Api.rs_sim_time_ns(World) * 1e-9, 3600.0);
			Falls = FLinearColor(Shown.rain, Time, FMath::Fmod(Now.wind_drift[0], Lap), FMath::Fmod(-Now.wind_drift[1], Lap));
			Set->SetVectorParameterValue(TEXT("Wind"), FLinearColor(Now.wind[0], -Now.wind[1], Now.wind[2], Shutter));
		}
		const double At = FPlatformTime::Seconds();
		EyeVelocity = (Eye - LastEye) / 100 / FMath::Max(At - LastLook, 1e-3);
		LastEye = Eye, LastLook = At;
		LookFrom(World, Eye, EyeVelocity);
	}
	Lay(World, Now.ground_version);
	if (Shown.wet > 0 || Shown.rain > 0 || Shown.snow > 0 || Shown.snow_cover > 0) MakeCover(World, SceneVersion, Eye);
}

void FRobosimWeather::Lay(const rs_world* World, uint32 Version)
{
	if (Version == GroundVersion || !Cover) return;
	TArray<uint8> Pairs;
	Pairs.SetNumUninitialized(RS_GROUND_SIDE * RS_GROUND_SIDE * 2);
	if (Version != 0 && !Api.rs_ground_map(World, Pairs.GetData())) return; // it is over already
	const bool bSwitch = (Version == 0) != (GroundVersion == 0);
	GroundVersion = Version;
	if (Version != 0)
	{
		// Both in one number, see LIES in make_materials.py. Rows run along SDF's y, which is Unreal's turned around.
		TArray<float> Rows;
		Rows.SetNumUninitialized(RS_GROUND_SIDE * RS_GROUND_SIDE);
		for (int32 Y = 0; Y < RS_GROUND_SIDE; ++Y)
			for (int32 X = 0; X < RS_GROUND_SIDE; ++X)
			{
				const uint8* Pair = &Pairs[((RS_GROUND_SIDE - 1 - Y) * RS_GROUND_SIDE + X) * 2];
				Rows[Y * RS_GROUND_SIDE + X] = Pair[0] * 256.f + Pair[1];
			}
		ENQUEUE_RENDER_COMMAND(RobosimGround)([Target = Cover->GameThread_GetRenderTargetResource(), Rows = MoveTemp(Rows)](FRHICommandListImmediate& RHICmdList)
		{
			FRHITexture* Texture = Target->GetRenderTargetTexture();
			if (!Texture) return;
			RHICmdList.Transition(FRHITransitionInfo(Texture, ERHIAccess::Unknown, ERHIAccess::CopyDest));
			RHICmdList.UpdateTexture2D(Texture, 0, FUpdateTextureRegion2D(0, MapPoints, 0, 0, RS_GROUND_SIDE, RS_GROUND_SIDE), RS_GROUND_SIDE * sizeof(float),
				reinterpret_cast<const uint8*>(Rows.GetData()));
			RHICmdList.Transition(FRHITransitionInfo(Texture, ERHIAccess::CopyDest, ERHIAccess::SRVMask));
		});
	}
	if (UMaterialParameterCollectionInstance* Set = bSwitch && Values ? Owner.GetWorld()->GetParameterCollectionInstance(Values) : nullptr)
	{
		FLinearColor Is;
		Set->GetVectorParameterValue(TEXT("Snow"), Is);
		Is.B = Version != 0 ? 1 / RS_GROUND_STEP : 0;
		Set->SetVectorParameterValue(TEXT("Snow"), Is);
	}
}

void FRobosimWeather::Blow(const rs_environment& Now, int64 Moment)
{
	UMaterialParameterCollectionInstance* Set = Values ? Owner.GetWorld()->GetParameterCollectionInstance(Values) : nullptr;
	if (!Set) return;
	const double Speed = FMath::Sqrt(FMath::Square(Now.wind[0]) + FMath::Square(Now.wind[1]));
	const FLinearColor Next(FMath::Fmod(Moment * 1e-9, 3600.0), FMath::Fmod(Now.wind_drift[0], Lap), FMath::Fmod(-Now.wind_drift[1], Lap), Speed);
	const bool bJump = FMath::Abs(Next.R - Air.R) > 1;  // another world, or a film that skips
	Set->SetVectorParameterValue(TEXT("AirBefore"), bJump ? Next : Air);
	Set->SetVectorParameterValue(TEXT("Air"), Next);
	// Waves follow the wind slowly: gusts only ruffle the water. Their phases do not depend on it, so a film may begin anywhere.
	const double Past = bJump || Sea.B < 0 ? 1 : 1 - FMath::Exp(-FMath::Abs(Next.R - Air.R) / 60);
	Sea = FLinearColor(FMath::Lerp(Sea.R, Now.wind[0], Past), FMath::Lerp(Sea.G, -Now.wind[1], Past), 0, 0);
	Set->SetVectorParameterValue(TEXT("Sea"), Sea);
	Set->SetVectorParameterValue(TEXT("Plants"), FLinearColor(PlantsReach, 0, 0, 0));
	Set->SetVectorParameterValue(TEXT("Grass"), FLinearColor(Now.grass[0], Now.grass[1], Now.grass[2], 0));
	Air = Next;
	if (Shown.rain <= 0 && Shown.snow <= 0) Set->SetVectorParameterValue(TEXT("Wind"), FLinearColor(Now.wind[0], -Now.wind[1], Now.wind[2], Shutter));
}

const FRobosimWeather::FCloud* FRobosimWeather::LoadCloud(const FString& File)
{
	if (const FCloud* Known = Volumes.Find(File)) return Known->Water ? Known : nullptr;
	FCloud& Cloud = Volumes.Add(File);
	FImage Image;
	// 8 squares side by side: the order in which clouds come in, then the layers from below. See scripts/assets/clouds.py.
	if (!FImageUtils::LoadImage(*File, Image) || Image.SizeX % 8 != 0 || Image.SizeY % (Image.SizeX / 8) != 0)
	{
		ROBOSIM_LOG(Warning, TEXT("%s is no file of clouds"), *File);
		return nullptr;
	}
	Image.GammaSpace = EGammaSpace::Linear; // numbers, no picture: as they stand in the file
	Image.ChangeFormat(ERawImageFormat::G8, EGammaSpace::Linear);
	const int32 Side = Image.SizeX / 8, Layers = Image.SizeY / Side * 8 - 1;
	const uint8* From = Image.RawData.GetData();
	const auto Copy = [&](uint8* To, int32 Square)
	{
		for (int32 Row = 0; Row < Side; ++Row, To += Side) FMemory::Memcpy(To, From + (int64(Square / 8) * Side + Row) * Image.SizeX + Square % 8 * Side, Side);
	};
	Cloud.Order = UTexture2D::CreateTransient(Side, Side, PF_G8);
	Cloud.Water = UVolumeTexture::CreateTransient(Side, Side, Layers, PF_G8);
	for (UTexture* T : {static_cast<UTexture*>(Cloud.Order), static_cast<UTexture*>(Cloud.Water)})
		T->SRGB = false, T->NeverStream = true, T->Filter = TF_Bilinear;
	FByteBulkData& Flat = Cloud.Order->GetPlatformData()->Mips[0].BulkData;
	Copy(static_cast<uint8*>(Flat.Lock(LOCK_READ_WRITE)), 0);
	Flat.Unlock();
	FByteBulkData& Deep = Cloud.Water->GetPlatformData()->Mips[0].BulkData;
	uint8* To = static_cast<uint8*>(Deep.Lock(LOCK_READ_WRITE));
	for (int32 K = 0; K < Layers; ++K) Copy(To + int64(K) * Side * Side, K + 1);
	Deep.Unlock();
	Cloud.Order->UpdateResource();
	Cloud.Water->UpdateResource();
	return &Cloud;
}

void FRobosimWeather::Drift(const rs_world* World, const rs_environment& Now, const FVector& Eye, int64 Moment)
{
	const auto Vector = [](double A, double B, double C, double D) { return FLinearColor(A, B, C, D); };
	int32 Many = 0;
	bool bIce = false;
	double Low = 1e9, High = 0, Closed = 0, Shade = 0;
	Under = 0;
	double Tower = 0, Sheet = 0;
	for (int32 I = 0; I < Now.cloud_count; ++I)
		if (Now.clouds[I].cover > 0.8 && Now.clouds[I].level < 2) Closed = FMath::Max(Closed, double(Now.clouds[I].base));
	for (int32 I = 0; I < Now.cloud_count; ++I)
	{
		const rs_cloud_layer& C = Now.clouds[I];
		const FString File = C.cover > 0 ? CloudFile(UTF8_TO_TCHAR(C.kind)) : FString();
		if (File.IsEmpty()) continue;
		const double Along = -C.along, X = FMath::Cos(Along), Y = FMath::Sin(Along);
		// Whole laps of the map away; its numbers stay small and the clouds where they are.
		const FVector2D Went(C.drift[0], -C.drift[1]);
		const double U = FMath::Fmod(Went.X * X + Went.Y * Y, C.period), V = FMath::Fmod(Went.Y * X - Went.X * Y, C.period);
		// Shreds end below the layer that rains.
		const double Thick = C.base < Closed - 50 ? FMath::Min(double(C.thick), Closed - C.base - 10) : C.thick;
		const FLinearColor A = Vector(C.base, Thick, 1 / C.period, C.cover), B = Vector(U * X - V * Y, U * Y + V * X, X, Y);
		const FCloudLook& L = LookOf(UTF8_TO_TCHAR(C.kind));
		if (C.level == 2)
		{
			if (bIce) continue;
			if (!Dome)
			{
				IceLook = UMaterialInstanceDynamic::Create(Load<UMaterialInterface>(TEXT("/Game/Robosim/M_Ice.M_Ice")), &Owner);
				Dome = NewObject<UStaticMeshComponent>(&Owner);
				Dome->SetMobility(EComponentMobility::Movable);
				Dome->SetStaticMesh(Load<UStaticMesh>(TEXT("/Engine/BasicShapes/Sphere.Sphere")));
				Dome->SetMaterial(0, IceLook);
				Dome->SetCollisionEnabled(ECollisionEnabled::NoCollision);
				Dome->SetCastShadow(false);
				Dome->SetVisibleInRayTracing(false);
				Dome->SetAffectDistanceFieldLighting(false);
				Dome->SetAffectDynamicIndirectLighting(false);
				Dome->SetWorldScale3D(FVector(4e5)); // 200 km around the viewer
				Dome->ComponentTags.Add(TEXT("sky"));
				Dome->RegisterComponent();
			}
			Dome->SetWorldLocation(Eye);
			IceLook->SetTextureParameterValue(TEXT("Map"), Owner.LoadTexture(File, false));
			IceLook->SetVectorParameterValue(TEXT("A"), A);
			IceLook->SetVectorParameterValue(TEXT("B"), B);
			IceLook->SetVectorParameterValue(TEXT("C"), Vector(C.depth, L.Fine, L.Fray, 0));
			bIce = true;
			continue;
		}
		const FCloud* Cloud = Many < 3 && CloudLook ? LoadCloud(File) : nullptr;
		if (!Cloud) continue;
		const auto Name = [Many](const TCHAR* What) { return FName(*FString::Printf(TEXT("%s%d"), What, Many)); };
		CloudLook->SetTextureParameterValue(Name(TEXT("Map")), Cloud->Order);
		CloudLook->SetTextureParameterValue(Name(TEXT("Vol")), Cloud->Water);
		CloudLook->SetVectorParameterValue(Name(TEXT("A")), A);
		CloudLook->SetVectorParameterValue(Name(TEXT("B")), B);
		// Whole laps of the fine turbulence within one of the clouds: no seams.
		const FVector2D Lean(C.lean[0], -C.lean[1]);
		const double Torn = 1 + 1.5 * FMath::Max(Lean.Size() - 0.15, 0.0); // a strong wind tears the edges
		CloudLook->SetVectorParameterValue(Name(TEXT("D")), Vector(L.Rim * TryOr(TEXT("Rim"), 1), Lean.X * X + Lean.Y * Y, Lean.Y * X - Lean.X * Y, 0));
		CloudLook->SetVectorParameterValue(Name(TEXT("C")), Vector(C.takes, L.Fray * Torn * TryOr(TEXT("Fray"), 1), FMath::RoundToDouble(C.period / L.Fine) / C.period, 0.12 * FMath::Clamp((C.cover - 0.85) / 0.15, 0.0, 1.0)));
		Shade = FMath::Max(Shade, double(C.cover));
		if (!FCStringAnsi::Strcmp(C.kind, "cumulonimbus")) Tower = C.cover;
		if (!FCStringAnsi::Strcmp(C.kind, "nimbostratus")) Sheet = C.cover;
		Under = FMath::Max(Under, C.cover * FMath::Clamp((Eye.Z / 100 - C.base - Thick * 0.7) / (Thick * 0.3 + 50), 0.0, 1.0));
		Low = FMath::Min(Low, C.base), High = FMath::Max(High, C.base + Thick);
		++Many;
	}
	if (Dome) Dome->SetVisibility(bIce);
	if (!CloudLook) return;
	for (int32 I = Many; I < 3; ++I) CloudLook->SetVectorParameterValue(*FString::Printf(TEXT("A%d"), I), FLinearColor(0, 0, 0, 0));
	CloudLook->SetScalarParameterValue(TEXT("Seconds"), FMath::Fmod(Moment * 1e-9, 1e5));
	// Below closed layers the light has gone through so much cloud that nothing is left of the blue of the sky.
	const float Grey = Closed > 0 ? 1 : FMath::Clamp(Sheet * 2, 0.0, 1.0);
	Threat = Shown.rain > 0 ? 0 : FMath::Clamp(Tower * 3, 0.0, 1.0) * FMath::Clamp(Sheet * 1.6, 0.0, 1.0);
	// Light that went about in the heaps of a fair day comes out of their undersides too; between closed layers it is lost.
	const float Fair = 1 - FMath::SmoothStep(0.3f, 0.7f, float(Shown.clouds));
	CloudLook->SetScalarParameterValue(TEXT("Again"), TryOr(TEXT("Again"), FMath::Lerp(0.55f, 0.88f, Fair)));
	CloudLook->SetScalarParameterValue(TEXT("Deep"), TryOr(TEXT("Deep"), FMath::Lerp(0.3f, 0.2f, Fair)));
	CloudLook->SetVectorParameterValue(TEXT("Shade"), Vector(TryOr(TEXT("Under"), 0.12f), TryOr(TEXT("Over"), 0.08f), 0, 0));
	CloudLook->SetVectorParameterValue(TEXT("White"), Vector(1, FMath::Lerp(1.f, TryOr(TEXT("Green"), 0.95f), Grey), FMath::Lerp(1.f, TryOr(TEXT("Blue"), 0.86f), Grey) * (1 - TryOr(TEXT("ThreatBlue"), 0.24f) * float(Threat)), 1));
	// Rain that falls out of towers is seen from afar, as a grey curtain down to the ground.
	double Floor = Low;
	const bool bCurtain = Now.shower >= 0 && Shown.rain + Shown.snow > 0;
	if (bCurtain)
	{
		const rs_cloud_layer& C = Now.clouds[Now.shower];
		if (!RainMap) RainMap = UTexture2D::CreateTransient(RS_SHOWER_SIDE, RS_SHOWER_SIDE, PF_G8), RainMap->SRGB = false, RainMap->NeverStream = true, RainMap->Filter = TF_Bilinear;
		if (uint8 Numbers[RS_SHOWER_SIDE * RS_SHOWER_SIDE]; RainVersion != int64(Now.shower_version) && Api.rs_shower_map(World, Numbers))
		{
			RainVersion = Now.shower_version;
			FByteBulkData& Bulk = RainMap->GetPlatformData()->Mips[0].BulkData;
			FMemory::Memcpy(Bulk.Lock(LOCK_READ_WRITE), Numbers, sizeof Numbers);
			Bulk.Unlock();
			RainMap->UpdateResource();
		}
		CloudLook->SetTextureParameterValue(TEXT("RainMap"), RainMap);
		const double Along = -C.along;
		CloudLook->SetVectorParameterValue(TEXT("RainA"), Vector(C.base, 1 / C.period, 1.076 * FMath::Pow(Shown.rain, 0.67) / 4343 + 5.545 * FMath::Pow(Shown.snow, 1.38) / 4343, Now.shower_beside));
		CloudLook->SetVectorParameterValue(TEXT("RainB"), Vector(FMath::Fmod(C.drift[0], 1e7), -FMath::Fmod(C.drift[1], 1e7), FMath::Cos(Along), FMath::Sin(Along)));
		CloudLook->SetVectorParameterValue(TEXT("RainC"), Vector(Now.shower_lag[0], -Now.shower_lag[1], 0, 0));
		Floor = 0;
	}
	else CloudLook->SetVectorParameterValue(TEXT("RainA"), Vector(0, 0, 0, 0));
	Clouds->SetVisibility(Many > 0);
	// Fields and woods throw back 15 % of the light, not the 40 % of Unreal; and nothing where the clouds shade them.
	const uint8 Ground = uint8(FMath::Lerp(TryOr(TEXT("Ground"), FMath::Lerp(108.f, 160.f, Fair)), 40.f, FMath::Clamp(Shade * 1.2, 0.0, 1.0)));
	if (const FColor Albedo(Ground, Ground, Ground); Clouds->GroundAlbedo != Albedo) Clouds->SetGroundAlbedo(Albedo);
	const FVector2f Next(Floor / 1000, (High - Floor) / 1000);
	// Among the clouds what is near counts: a shorter way in finer steps, else they look like sand.
	const bool bNowAmong = Eye.Z / 100 > Low - 100 && Eye.Z / 100 < High + 100;
	if (Many == 0 || (Next.Equals(Layer, 0.005f) && bNowAmong == bAmong)) return;
	Layer = Next;
	bAmong = bNowAmong;
	Clouds->SetLayerBottomAltitude(Layer.X);
	Clouds->SetLayerHeight(Layer.Y);
	Clouds->SetTracingMaxDistance(bAmong ? 30 : 80);
	Clouds->SetTracingStartMaxDistance(350);
	Clouds->SetViewSampleCountScale(bAmong ? TryOr(TEXT("Among"), 20.f) : Layer.Y > 6 ? 5 : 3);
	// So many steps are only paid for within clouds: through clear air it goes four at a time. From far away that would miss whole clouds.
	static IConsoleVariable* const Most = IConsoleManager::Get().FindConsoleVariable(TEXT("r.VolumetricCloud.ViewRaySampleMaxCount"));
	static IConsoleVariable* const Clear = IConsoleManager::Get().FindConsoleVariable(TEXT("r.VolumetricCloud.StepSizeOnZeroConservativeDensity"));
	if (Most) Most->Set(bAmong ? 3000.f : 768.f, ECVF_SetByCode);
	if (Clear) Clear->Set(bAmong ? 4 : 1, ECVF_SetByCode);
	Clouds->SetShadowTracingDistance(FMath::Clamp(Layer.Y * 1.2f, 1.5f, 8.f));
}

void FRobosimWeather::LookFrom(const rs_world* World, const FVector& Place, const FVector& Velocity)
{
	if (Shown.rain <= 0 && Shown.snow <= 0) return;
	UMaterialParameterCollectionInstance* Set = Values ? Owner.GetWorld()->GetParameterCollectionInstance(Values) : nullptr;
	if (!Set) return;
	double OfRain = Shown.rain, OfSnow = Shown.snow;
	if (bByHeight || bShowers)
	{
		rs_air Here;
		const double At[3] = {Place.X / 100, -Place.Y / 100, Place.Z / 100};
		Api.rs_air_at(World, At, &Here);
		OfRain = Here.rain, OfSnow = Here.snow;
	}
	Set->SetVectorParameterValue(TEXT("Fall"), FLinearColor(OfRain, Falls.G, Falls.B, Falls.A));
	Set->SetVectorParameterValue(TEXT("Now"), FLinearColor(Shown.wet, FMath::Clamp(FMath::Sqrt(OfRain / HeavyRain), 0.0, 1.0), Shown.clouds, Shown.season > 0 ? Shown.season : 7));
	Set->SetVectorParameterValue(TEXT("Snow"), FLinearColor(Shown.snow_cover, FMath::Clamp(FMath::Sqrt(OfSnow / HeavySnow), 0.0, 1.0), GroundVersion != 0 ? 1 / RS_GROUND_STEP : 0, 0));
	const FVector V = Velocity.SizeSquared() < 60 * 60 ? Velocity : FVector::ZeroVector; // it was put somewhere else
	Set->SetVectorParameterValue(TEXT("Viewer"), FLinearColor(V.X, V.Y, V.Z, 0));
	Set->DeferredUpdateRenderState(false); // the values reach the pictures in their order
}

void FRobosimWeather::Mist(double Extinction)
{
	if (!Fog) return;
	// Unreal leaves 2^(-density / 1000) after a centimetre.
	const float Density = Extinction * 10 / UE_LN2;
	if (Fog->IsVisible() != Density > 0) Fog->SetVisibility(Density > 0);
	if (FMath::Abs(Fog->FogDensity - Density) > 0.01f * Density) Fog->SetFogDensity(Density);
}

void FRobosimWeather::Expose(double Falling, double Extinction)
{
	if (!Look) return;
	const float Covered = Shown.clouds;
	// A camera sets its white by the light: closed clouds, white on their sunny side, come out grey, and the shade below an empty sky not blue.
	Look->Settings.WhiteTemp = FMath::Lerp(6500.f, FMath::Lerp(5750.f, 6900.f, FMath::Clamp(float(Extinction) / 0.0004f, 0.f, 1.f)), FMath::Square(Covered)) + TryOr(TEXT("Warm"), 500.f) * FMath::Square(1 - FMath::Clamp(Covered / 0.25f, 0.f, 1.f));
	static const float Stops = [] { float Value = 0; FParse::Value(FCommandLine::Get(), TEXT("RobosimStops="), Value); return FMath::Clamp(Value, -5.f, 5.f); }();
	// The eye takes fog, snow and a closed sky for bright, not for grey.
	const float Pale = FMath::Max(1 - FMath::Exp(-300 * float(Extinction)), 0.15f * FMath::Square(Covered));
	// Below a closed sky, many times brighter than the land, a camera lets the sky nearly burn out; in the sun it saves the bright leaves.
	Look->Settings.AutoExposureHighPercent = FMath::Lerp(84.f, 58.f, FMath::Square(Covered));
	// Thick fog comes out light grey, 150 to 180 of 255, and land in the rain is not dusk; but a storm is darker than rain.
	const float Drops = FMath::Clamp(float(Falling) / 2, 0.f, 1.f), Storm = FMath::Clamp(float(Falling - 8) / 32, 0.f, 1.f);
	Look->Settings.AutoExposureBias = FMath::Lerp(0.2f, -0.3f, FMath::Square(Covered)) + (1.1f + 4.f * FMath::Square(1 - Covered)) * Pale + 1.5f * FMath::Square(Pale)
		+ (1.05f + 0.6f * FMath::Square(Covered)) * float(Shown.snow_cover) * (1 - 0.6f * FMath::Square(Pale)) + 0.5f * Drops - 1.3f * Storm
		// Thin mist takes the glare from the sky, and the camera, which measured that, would make a grey day dusk.
		+ 0.3f * FMath::Square(Covered) * FMath::Clamp(float(Extinction) / 0.0003f, 0.f, 1.f) * (1 - 0.9f * FMath::Square(Pale)) * (1 - 0.6f * Storm)
		+ Stops;
	Exposed = Look->Settings.AutoExposureBias;
	if (Haze)
	{
		// A camera shows the blue of a fair sky as bright as the land below it, L* 65 to 80 in films of drones; measured it is darker. The light on the land stays as it is.
		const float Open = 1 - FMath::SmoothStep(0.3f, 0.75f, Covered), Heaven = FMath::Lerp(1.f, TryOr(TEXT("Heaven"), 1.7f), Open);
		Haze->SetSkyLuminanceFactor(FLinearColor(Heaven * FMath::Lerp(1.f, 0.88f, Open), Heaven, Heaven * FMath::Lerp(1.f, 1.12f, Open)));
		if (Ambient) Ambient->SetIntensity(FMath::Pow(Heaven, -0.6f)); // clouds and land give some of it, and they stay as they are
	}
}

void FRobosimWeather::Show(const rs_environment& Now, UDirectionalLightComponent* Sun)
{
	Shown = Now.weather;
	bByHeight = Now.temperature_given;
	if (Now.extinction > 0 && !Fog)
	{
		Fog = NewObject<UExponentialHeightFogComponent>(&Owner);
		Fog->SetupAttachment(Owner.GetRootComponent());
		Fog->RegisterComponent();
		Fog->SetFogHeightFalloff(0.02f); // half as dense 500 m higher
		Fog->SetVolumetricFog(true);     // lamps shine into it
		Fog->SetVolumetricFogDistance(10000);
		Fog->SetVolumetricFogAlbedo(FColor(250, 250, 250));
		// Its light comes from all of the sky, so it is white and not blue.
		Fog->SetSkyAtmosphereAmbientContributionColorScale(FLinearColor(1.4f, 1.05f, 0.72f));
	}
	if (Now.shower < 0) Mist(Now.extinction);
	const float Covered = Shown.clouds;
	// The blue in front of far hills is sunlight that the air scatters: below a closed sky there is little of it.
	if (Haze) Haze->SetAerialPespectiveViewDistanceScale(FMath::Lerp(TryOr(TEXT("Air"), 0.4f), 0.15f, FMath::Square(Covered)));
	if (Sun)
	{
		Sun->bCastCloudShadows = Covered > 0;
		Sun->CloudShadowExtent = 20; // km
		Sun->CloudShadowMapResolutionScale = 4; // a point each 20 m: with Unreal's 80 m a shadow has corners, which shows on water in the sun
		Sun->MarkRenderStateDirty();
	}
	if (Now.shower < 0) Expose(Shown.rain, Now.extinction);
	const float Flakes = FMath::Clamp(FMath::Sqrt(Shown.snow / HeavySnow), 0.0, 1.0);
	const bool bEither = bByHeight && Shown.rain + Shown.snow > 0;
	if ((Flakes > 0 || bEither) && !Snow) Snow = MakeDrops(TEXT("/Game/Robosim/M_Snow.M_Snow"), {14000, 8000});
	if (Snow) Snow->SetVisibility(Flakes > 0 || bEither);
	const float Drops = FMath::Clamp(FMath::Sqrt(Shown.rain / HeavyRain), 0.0, 1.0);
	if ((Drops > 0 || bEither) && !Rain) Rain = MakeDrops(TEXT("/Game/Robosim/M_Rain.M_Rain"), {90000, 30000, 8000}); // as in the material
	if (Rain) Rain->SetVisibility(Drops > 0 || bEither);
	if (UMaterialParameterCollectionInstance* Set = Values ? Owner.GetWorld()->GetParameterCollectionInstance(Values) : nullptr)
	{
		Set->SetVectorParameterValue(TEXT("Now"), FLinearColor(Shown.wet, Drops, Covered, Shown.season > 0 ? Shown.season : 7));
		Set->SetVectorParameterValue(TEXT("Snow"), FLinearColor(Shown.snow_cover, Flakes, GroundVersion != 0 ? 1 / RS_GROUND_STEP : 0, 0));
	}
}

UStaticMeshComponent* FRobosimWeather::MakeDrops(const TCHAR* Material, std::initializer_list<int32> Kinds)
{
	UMaterialInterface* Streaks = Load<UMaterialInterface>(Material);
	if (!Streaks) return nullptr;
	FMeshDescription Drops;
	FStaticMeshAttributes Attributes(Drops);
	Attributes.Register();
	const FPolygonGroupID Group = Drops.CreatePolygonGroup();
	Attributes.GetPolygonGroupMaterialSlotNames()[Group] = TEXT("Rain");
	TVertexInstanceAttributesRef<FVector2f> Uvs = Attributes.GetVertexInstanceUVs();
	Uvs.SetNumChannels(2);
	FRandomStream Random(7);
	float Which = 0;
	for (const int32 Many : Kinds)
	{
		for (int32 I = 0; I < Many; ++I)
		{
			const FVector3f Seed(Random.FRand() * 1000, Random.FRand() * 1000, Random.FRand() * 1000);
			const FVector2f Kind(Random.FRand(), Which);
			FVertexInstanceID Corners[4];
			for (int32 C = 0; C < 4; ++C)
			{
				const FVertexID Vertex = Drops.CreateVertex();
				// The corners differ by a hair, or the builder drops the triangles.
				Attributes.GetVertexPositions()[Vertex] = Seed + FVector3f(C & 1, C >> 1, 0) * 0.01f;
				Corners[C] = Drops.CreateVertexInstance(Vertex);
				Attributes.GetVertexInstanceNormals()[Corners[C]] = FVector3f::ZAxisVector;
				Uvs.Set(Corners[C], 0, FVector2f(C & 1 ? 1 : -1, C >> 1 ? 1 : -1));
				Uvs.Set(Corners[C], 1, Kind);
			}
			Drops.CreateTriangle(Group, {Corners[0], Corners[1], Corners[3]});
			Drops.CreateTriangle(Group, {Corners[0], Corners[3], Corners[2]});
		}
		++Which;
	}
	UStaticMesh* Mesh = NewObject<UStaticMesh>(&Owner);
	Mesh->GetStaticMaterials().Add(FStaticMaterial(Streaks, TEXT("Rain")));
	Mesh->GetStaticMaterials().Last().UVChannelData = FMeshUVChannelInfo(1.f);
	UStaticMesh::FBuildMeshDescriptionsParams Params;
	Params.bBuildSimpleCollision = false;
	Params.bFastBuild = true;
	Params.bCommitMeshDescription = false;
#if WITH_EDITOR
	Params.bMarkPackageDirty = false;
#endif
	Mesh->BuildFromMeshDescriptions({&Drops}, Params);
	UStaticMeshComponent* Drawn = NewObject<UStaticMeshComponent>(&Owner);
	Drawn->SetMobility(EComponentMobility::Movable);
	Drawn->SetStaticMesh(Mesh);
	Drawn->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Drawn->SetCastShadow(false);
	Drawn->SetBoundsScale(1e5f); // the drops are wherever the viewer is
	Drawn->RegisterComponent();
	return Drawn;
}

void FRobosimWeather::MakeCover(const rs_world* World, uint64 SceneVersion, const FVector& Eye)
{
	if (Making.IsValid())
	{
		if (!Making.IsReady()) return;
		FMap Map = Making.Consume();
		Making.Reset();
		if (Cover)
		{
			ENQUEUE_RENDER_COMMAND(RobosimCover)([Target = Cover->GameThread_GetRenderTargetResource(), Heights = MoveTemp(Map.Heights)](FRHICommandListImmediate& RHICmdList)
			{
				FRHITexture* Texture = Target->GetRenderTargetTexture();
				if (!Texture) return;
				RHICmdList.Transition(FRHITransitionInfo(Texture, ERHIAccess::Unknown, ERHIAccess::CopyDest));
				RHICmdList.UpdateTexture2D(Texture, 0, FUpdateTextureRegion2D(0, 0, 0, 0, MapPoints, MapPoints), MapPoints * sizeof(float),
					reinterpret_cast<const uint8*>(Heights.GetData()));
				RHICmdList.Transition(FRHITransitionInfo(Texture, ERHIAccess::CopyDest, ERHIAccess::SRVMask));
			});
		}
		if (UMaterialParameterCollectionInstance* Set = Values ? Owner.GetWorld()->GetParameterCollectionInstance(Values) : nullptr)
			Set->SetVectorParameterValue(TEXT("CoverPlace"), FLinearColor(Map.Corner.X, Map.Corner.Y, MapSize, 0));
	}
	const FVector2D At(Eye.X / 100, Eye.Y / 100);
	const double Now = FPlatformTime::Seconds();
	const bool bFar = FVector2D::DistSquared(At, Middle) > FMath::Square(MapSize / 6);
	if (!bFar && (MapVersion == SceneVersion || Now - MapTime < 1)) return;
	Middle = At, MapVersion = SceneVersion, MapTime = Now;
	Making = Async(EAsyncExecution::ThreadPool, [this, World, At]
	{
		// Rows run along SDF's y, which is Unreal's turned around.
		FMap Map{FVector2D(At.X - MapSize / 2, At.Y - MapSize / 2), {}};
		TArray<float> Rows;
		Rows.SetNumUninitialized(MapPoints * MapPoints);
		if (Api.rs_top(World, Map.Corner.X + MapStep / 2, -(At.Y + MapSize / 2) + MapStep / 2, MapStep, MapPoints, MapPoints, Rows.GetData()) != 0)
			for (float& H : Rows) H = -1e30f;
		// Panes and joints up to 2 m wide are often missing in the model of a roof.
		Spread(Rows, 2, true);
		Spread(Rows, 2, false);
		Map.Heights.SetNumUninitialized(Rows.Num());
		for (int32 Y = 0; Y < MapPoints; ++Y)
			FMemory::Memcpy(&Map.Heights[Y * MapPoints], &Rows[(MapPoints - 1 - Y) * MapPoints], MapPoints * sizeof(float));
		return Map;
	});
}
