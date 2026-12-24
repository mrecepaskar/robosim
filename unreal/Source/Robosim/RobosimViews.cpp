#include "RobosimViews.h"

#include "Components/LineBatchComponent.h"
#include "Engine/Texture2D.h"
#include "RobosimWorld.h"

FRobosimViews::FRobosimViews(ARobosimWorld& InRobots) : Robots(&InRobots) {}
FRobosimViews::~FRobosimViews() { CloseAll(); }

void FRobosimViews::AddReferencedObjects(FReferenceCollector& Collector)
{
	for (const TSharedPtr<FView>& V : Open)
	{
		Collector.AddReferencedObject(V->Texture);
		Collector.AddReferencedObject(V->Points);
	}
}

bool FRobosimViews::IsOpen(const FString& Topic) const
{
	return Open.ContainsByPredicate([&](const TSharedPtr<FView>& V) { return V->Topic == Topic; });
}

FString FRobosimViews::Toggle(const FString& Topic)
{
	const int32 Known_ = Open.IndexOfByPredicate([&](const TSharedPtr<FView>& V) { return V->Topic == Topic; });
	if (Known_ != INDEX_NONE)
	{
		Close(*Open[Known_]);
		Open.RemoveAt(Known_);
		return FString();
	}
	ARobosimWorld* World = Robots.Get();
	rs_world* W = World && World->GetRunner() ? World->GetRunner()->World() : nullptr;
	if (!W) return TEXT("no world is open");
	if (Open.Num() >= MaxViews) return FString::Printf(TEXT("%d views are open already, close one first"), MaxViews);
	char Err[256] = "";
	const TSharedPtr<FView> View = MakeShared<FView>();
	View->Topic = Topic;
	View->Handle = World->GetApi().rs_view_open(W, TCHAR_TO_UTF8(*Topic), Err, sizeof Err);
	if (!View->Handle) return UTF8_TO_TCHAR(Err);
	Open.Add(View);
	return FString();
}

void FRobosimViews::Close(FView& View)
{
	if (View.Handle && Robots.IsValid()) Robots->GetApi().rs_view_close(View.Handle);
	View.Handle = nullptr;
	if (IsValid(View.Points)) View.Points->DestroyComponent();
}

void FRobosimViews::CloseAll()
{
	for (const TSharedPtr<FView>& V : Open) Close(*V);
	Open.Reset();
	Known.Reset();
	NextList = 0;
}

void FRobosimViews::Tick(bool bListShown)
{
	ARobosimWorld* World = Robots.Get();
	rs_world* W = World && World->GetRunner() ? World->GetRunner()->World() : nullptr;
	if (!W) return;
	const FRobosimApi& Api = World->GetApi();
	const double Now = FPlatformTime::Seconds();
	if (bListShown && Now >= NextList)
	{
		NextList = Now + 1;
		TArray<rs_topic> Found;
		Found.SetNumZeroed(Api.rs_topics(W, nullptr, 0) + 16);
		Found.SetNum(FMath::Min<size_t>(Found.Num(), Api.rs_topics(W, Found.GetData(), Found.Num())));
		// What can be seen comes first.
		auto Rank = [](const FString& Type) { return Type.EndsWith(TEXT(".Image")) ? 0 : Type.EndsWith(TEXT(".LaserScan")) ? 1 : 2; };
		TArray<TSharedPtr<FTopic>> List;
		for (const rs_topic& T : Found) List.Add(MakeShared<FTopic>(FTopic{UTF8_TO_TCHAR(T.name), UTF8_TO_TCHAR(T.type)}));
		List.StableSort([&](const TSharedPtr<FTopic>& A, const TSharedPtr<FTopic>& B) { return Rank(A->Type) < Rank(B->Type); });
		bool bSame = List.Num() == Known.Num();
		for (int32 I = 0; bSame && I < List.Num(); ++I) bSame = List[I]->Name == Known[I]->Name && List[I]->Type == Known[I]->Type;
		if (!bSame) Known = MoveTemp(List);
	}
	for (const TSharedPtr<FView>& V : Open)
	{
		const rs_view_data& Data = *Api.rs_view_read(V->Handle);
		V->Rate = Data.rate;
		if (V->Messages != Data.messages) V->Messages = Data.messages, V->Changed = Now;
		if (Now - V->Changed > 0.5) continue; // converted a little after it is counted
		V->Kind = Data.kind;
		V->Type = UTF8_TO_TCHAR(Data.type);
		V->Text = UTF8_TO_TCHAR(Data.text);
		bool bSame = V->Names.Num() == int32(Data.number_count);
		V->Values.SetNumUninitialized(Data.number_count);
		for (size_t I = 0; I < Data.number_count; ++I)
		{
			V->Values[I] = Data.numbers[I].value;
			bSame = bSame && V->Names[I] == UTF8_TO_TCHAR(Data.numbers[I].name);
		}
		if (!bSame)
		{
			V->Names.Reset();
			for (size_t I = 0; I < Data.number_count; ++I) V->Names.Add(UTF8_TO_TCHAR(Data.numbers[I].name));
		}
		for (FView::FCurve& C : V->Curves) C.Samples = Samples(*V, C.Name);
		if (Data.kind == RS_VIEW_IMAGE) ShowPicture(*V, Data);
		else if (Data.kind == RS_VIEW_POINTS) ShowPoints(*V, Data);
	}
}

TArray<rs_sample> FRobosimViews::Samples(const FView& View, const FString& Number) const
{
	const FRobosimApi& Api = Robots->GetApi();
	const FTCHARToUTF8 Name(*Number);
	TArray<rs_sample> All;
	All.SetNumUninitialized(Api.rs_view_samples(View.Handle, Name.Get(), nullptr, 0) + 16);
	All.SetNum(FMath::Min<size_t>(All.Num(), Api.rs_view_samples(View.Handle, Name.Get(), All.GetData(), All.Num())), EAllowShrinking::No);
	return All;
}

FString FRobosimViews::ToggleCurve(FView& View, const FString& Number)
{
	if (!Robots.IsValid()) return FString();
	const int32 At = View.Curves.IndexOfByPredicate([&](const FView::FCurve& C) { return C.Name == Number; });
	if (At == INDEX_NONE && View.Curves.Num() >= MaxCurves) return FString::Printf(TEXT("%d curves are drawn already, take one away first"), MaxCurves);
	Robots->GetApi().rs_view_keep(View.Handle, TCHAR_TO_UTF8(*Number), At == INDEX_NONE);
	if (At != INDEX_NONE)
	{
		View.Curves.RemoveAt(At);
		return FString();
	}
	// The others keep their colours.
	int32 Slot = 0;
	while (View.Curves.ContainsByPredicate([&](const FView::FCurve& C) { return C.Slot == Slot; })) ++Slot;
	View.Curves.Add({Number, Slot, {}});
	return FString();
}

FString FRobosimViews::Table(const FView& View) const
{
	FString Out = TEXT("time");
	int32 Rows = 0, Longest = 0;
	for (int32 I = 0; I < View.Curves.Num(); ++I)
	{
		Out += TEXT(",") + View.Curves[I].Name;
		if (View.Curves[I].Samples.Num() > Rows) Rows = View.Curves[I].Samples.Num(), Longest = I;
	}
	Out += TEXT("\n");
	// All come from the same messages, so they end together; some began later.
	for (int32 Row = Rows; Row > 0; --Row)
	{
		Out += FString::Printf(TEXT("%.6f"), View.Curves[Longest].Samples.Last(Row - 1).time);
		for (const FView::FCurve& C : View.Curves) Out += Row <= C.Samples.Num() ? FString::Printf(TEXT(",%.9g"), C.Samples.Last(Row - 1).value) : FString(TEXT(","));
		Out += TEXT("\n");
	}
	return Out;
}

void FRobosimViews::ShowPicture(FView& View, const rs_view_data& Data)
{
	const int32 Width = Data.width, Height = Data.height;
	if (!View.Texture || View.Texture->GetSizeX() != Width || View.Texture->GetSizeY() != Height)
	{
		View.Texture = UTexture2D::CreateTransient(Width, Height, PF_R8G8B8A8);
		if (!View.Texture) return;
		View.Texture->SRGB = true;
		View.Texture->NeverStream = true;
		View.Texture->Filter = Width < 200 ? TF_Nearest : TF_Bilinear;
		View.Texture->UpdateResource();
		View.Size = FVector2D(Width, Height);
		View.Brush = FSlateBrush();
		View.Brush.SetResourceObject(View.Texture);
		View.Brush.ImageSize = FVector2f(Width, Height);
		View.Brush.DrawAs = ESlateBrushDrawType::Image;
	}
	// The render thread reads these after this function has ended.
	const size_t Bytes = size_t(Width) * Height * 4;
	uint8* Pixels = static_cast<uint8*>(FMemory::Malloc(Bytes));
	FMemory::Memcpy(Pixels, Data.rgba, Bytes);
	FUpdateTextureRegion2D* Region = new FUpdateTextureRegion2D(0, 0, 0, 0, Width, Height);
	View.Texture->UpdateTextureRegions(0, 1, Region, Width * 4, 4, Pixels, [](uint8* Old, const FUpdateTextureRegion2D* R)
	{
		FMemory::Free(Old);
		delete R;
	});
}

void FRobosimViews::ShowPoints(FView& View, const rs_view_data& Data)
{
	if (!View.Points)
	{
		View.Points = NewObject<ULineBatchComponent>(Robots.Get());
		View.Points->SetHiddenInSceneCapture(true); // the robot's cameras must not see them
		View.Points->SetCastShadow(false);
		View.Points->RegisterComponent();
	}
	constexpr size_t Most = 40000;
	const size_t Every = FMath::DivideAndRoundUp(FMath::Max<size_t>(Data.point_count, 1), Most);
	float Low = MAX_flt, High = -MAX_flt;
	for (size_t I = 0; I < Data.point_count; I += Every)
	{
		Low = FMath::Min(Low, Data.points[3 * I + 2]);
		High = FMath::Max(High, Data.points[3 * I + 2]);
	}
	TArray<FBatchedPoint>& Points = View.Points->BatchedPoints;
	Points.Reset();
	for (size_t I = 0; I < Data.point_count; I += Every)
	{
		const float* P = Data.points + 3 * I;
		const float Share = High > Low ? (P[2] - Low) / (High - Low) : 0;
		// From blue at the bottom to red at the top.
		Points.Add(FBatchedPoint(FVector(P[0], -P[1], P[2]) * 100, FLinearColor::MakeFromHSV8(uint8(170 * (1 - Share)), 230, 255), 5.f, 0.f, SDPG_World));
	}
	View.Points->MarkRenderStateDirty();
}
