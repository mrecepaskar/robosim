// Add-ons: worlds and models that are too large for the package. api/robosim_packs.py fetches them; here is what the window
// shows of it. A download goes on when the window closes, and what it has reached stands in files that this reads.
#include "RobosimEditor.h"
#include "RobosimEditorUi.h"

#include "HAL/FileManager.h"
#include "HAL/PlatformProcess.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "RobosimStyle.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Widgets/Images/SImage.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScrollBox.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Text/STextBlock.h"

#define LOCTEXT_NAMESPACE "Robosim"

using namespace RobosimUi;

namespace
{
	FString Variable(const TCHAR* Name, const FString& Otherwise)
	{
		const FString Is = FPlatformMisc::GetEnvironmentVariable(Name);
		return Is.IsEmpty() ? Otherwise : Is;
	}

	/** The folder with api, config and assets, in the package as in the source tree. */
	FString Program() { return FPaths::ConvertRelativePathToFull(UiFolder() / TEXT("../..")); }

	/** Where the add-ons are, as api/robosim_packs.py has it. */
	FString AddOnsFolder()
	{
		return Variable(TEXT("ROBOSIM_PACKS"), Variable(TEXT("XDG_DATA_HOME"), Variable(TEXT("HOME"), FString()) / TEXT(".local/share")) / TEXT("robosim-packs"));
	}

	TSharedPtr<FJsonObject> ReadJson(const FString& File)
	{
		FString Read;
		TSharedPtr<FJsonObject> Out;
		if (FPaths::FileExists(File) && FFileHelper::LoadFileToString(Read, *File)) FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Read), Out);
		return Out;
	}
}

FText RobosimUi::SizeOfFile(double Bytes)
{
	return FText::FromString(Bytes >= 1e9 ? FString::Printf(TEXT("%.1f GB"), Bytes / 1e9) : FString::Printf(TEXT("%.0f MB"), FMath::Max(Bytes / 1e6, 1.0)));
}

void FRobosimEditor::ReadPacks()
{
	if (Packs.IsEmpty())
	{
		const TSharedPtr<FJsonObject> All = ReadJson(Variable(TEXT("ROBOSIM_PACKS_LIST"), Program() / TEXT("config/packs.json")));
		const TSharedPtr<FJsonObject>* Named = nullptr;
		if (!All || !All->TryGetObjectField(TEXT("packs"), Named)) return;
		for (const auto& [Name, Value] : (*Named)->Values)
		{
			const TSharedPtr<FJsonObject>* P = nullptr;
			if (!Value->TryGetObject(P)) continue;
			FPack& One = Packs.Add_GetRef(FPack{FString(Name)});
			(*P)->TryGetStringField(TEXT("title"), One.Title);
			(*P)->TryGetStringField(TEXT("about"), One.About);
			(*P)->TryGetStringField(TEXT("sha256"), One.Sum);
			(*P)->TryGetNumberField(TEXT("size"), One.Size);
			(*P)->TryGetStringArrayField(TEXT("needs"), One.Needs);
			(*P)->TryGetStringArrayField(TEXT("worlds"), One.Worlds);
			if (const FString Shot = UiFolder() / TEXT("worlds") / One.Name + TEXT(".jpg"); FPaths::FileExists(Shot)) One.Picture = Shot;
			else if (const FString Other = UiFolder() / TEXT("packs") / One.Name + TEXT(".jpg"); FPaths::FileExists(Other)) One.Picture = Other;
		}
	}
	const FString Folder = AddOnsFolder();
	for (FPack& P : Packs)
	{
		FString Sum;
		const EPack Was = P.State;
		if (!FPaths::FileExists(Folder / P.Name / TEXT(".pack"))) P.State = EPack::Away;
		else P.State = FFileHelper::LoadFileToString(Sum, *(Folder / P.Name / TEXT(".pack"))) && Sum.TrimStartAndEnd() == P.Sum ? EPack::Here : EPack::Old;
		P.Error.Reset();
		if (const TSharedPtr<FJsonObject> Told = ReadJson(Folder / TEXT(".") + P.Name + TEXT(".json")))
		{
			double Pid = 0;
			if (!Told->TryGetStringField(TEXT("error"), P.Error) && Told->TryGetNumberField(TEXT("pid"), Pid) && IFileManager::Get().DirectoryExists(*FString::Printf(TEXT("/proc/%d"), int32(Pid))))
				P.State = EPack::Coming, Told->TryGetNumberField(TEXT("share"), P.Share), Told->TryGetNumberField(TEXT("size"), P.Coming);
		}
		if (Was == EPack::Coming && P.State != EPack::Coming) Say(P.Error.IsEmpty() ? P.Title + TEXT(" is here") : P.Error, !P.Error.IsEmpty());
		// Its worlds and models are there now, or no more.
		if (Was != P.State && (Was == EPack::Here || P.State == EPack::Here)) bPacksChanged = true;
	}
}

double FRobosimEditor::PackDownload(const FString& Name) const
{
	const FPack* P = PackOf(Name);
	if (!P) return 0;
	double Bytes = P->State == EPack::Here ? 0 : P->Size;
	for (const FString& Other : P->Needs) Bytes += PackDownload(Other);
	return Bytes;
}

void FRobosimEditor::Pack(const TCHAR* What, const FString& Name)
{
	// It lives on without this window, so no pipe holds it.
	FProcHandle Process = FPlatformProcess::CreateProc(TEXT("/usr/bin/env"), *FString::Printf(TEXT("-u PYTHONHOME -u LD_LIBRARY_PATH python3 -B \"%s\" %s %s"), *(Program() / TEXT("api/robosim_packs.py")), What, *Name),
		true, true, true, nullptr, 0, nullptr, nullptr);
	if (!Process.IsValid()) return Say(TEXT("Cannot start python3, which fetches add-ons"), true);
	Say((FCString::Strcmp(What, TEXT("add")) ? TEXT("Deleting ") : TEXT("Fetching ")) + PackOf(Name)->Title + TEXT(" ..."));
}

void FRobosimEditor::TickPacks()
{
	const double Time = FPlatformTime::Seconds();
	const bool bComing = Packs.ContainsByPredicate([](const FPack& P) { return P.State == EPack::Coming; });
	if ((!bHome && !bComing && Packs.Num()) || Time < PacksRead + 0.3) return;
	PacksRead = Time;
	const bool bFirst = Packs.IsEmpty();
	ReadPacks();
	if (!bPacksChanged) return;
	bPacksChanged = false;
	if (bFirst) return;
	Assets.Reset();
	FindAssets();
	++PacksVersion; // the window lists worlds and models again
}

// The window

/** What stands on the button or beside it: how large it is, how far it is. */
static FText PackSays(const FRobosimEditor* E, const FString& Name)
{
	const FRobosimEditor::FPack* P = E->PackOf(Name);
	if (!P) return FText();
	switch (P->State)
	{
	case FRobosimEditor::EPack::Here: return LOCTEXT("PackHere", "Installed");
	case FRobosimEditor::EPack::Coming: return FText::Format(LOCTEXT("PackComing", "{0} of {1}"), FText::AsPercent(P->Share), SizeOfFile(P->Coming));
	case FRobosimEditor::EPack::Old: return FText::Format(LOCTEXT("PackOld", "Update, {0}"), SizeOfFile(P->Size));
	default: return FText::Format(LOCTEXT("PackAway", "Download, {0}"), SizeOfFile(E->PackDownload(Name)));
	}
}

TSharedRef<SWidget> SRobosimEditor::PackState(const FString& Name)
{
	const auto* E = Editor.Pin().Get();
	const auto Coming = [E, Name] { const auto* P = E->PackOf(Name); return P && P->State == FRobosimEditor::EPack::Coming; };
	return SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight()
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 5, 0)[IconImage(FString(TEXT("download")), 11, FSlateColor(Accent))]
			+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)[SNew(STextBlock).Font(Font(8, true)).ColorAndOpacity(Accent).Text_Lambda([E, Name] { return PackSays(E, Name); })]
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 3, 0, 0)
		[SNew(SBox).HeightOverride(4).Visibility(When(Coming))
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().FillWidth(TAttribute<float>::CreateLambda([E, Name] { const auto* P = E->PackOf(Name); return P ? float(P->Share) : 0.0f; }))[SNew(SImage).Image(White()).ColorAndOpacity(Accent)]
				+ SHorizontalBox::Slot().FillWidth(TAttribute<float>::CreateLambda([E, Name] { const auto* P = E->PackOf(Name); return P ? float(1 - P->Share) : 1.0f; }))[SNew(SImage).Image(White()).ColorAndOpacity(FLinearColor(0.1f, 0.11f, 0.13f))]
			]
		];
}

TSharedRef<SWidget> SRobosimEditor::PacksBox()
{
	FRobosimEditor* E = Editor.Pin().Get();
	return SNew(SBorder).BorderImage(Shade()).HAlign(HAlign_Center).VAlign(VAlign_Center).Visibility(When([E] { return E->bPacks; }))
		.OnMouseButtonDown_Lambda([E](const FGeometry&, const FPointerEvent&) { E->bPacks = false; return FReply::Handled(); })
		[
			SNew(SBox).WidthOverride(820).MaxDesiredHeight(800)
			[
				SNew(SBorder).BorderImage(Panel()).Padding(24).OnMouseButtonDown_Lambda([](const FGeometry&, const FPointerEvent&) { return FReply::Handled(); })
				[
					SNew(SVerticalBox)
					+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 14)
					[
						SNew(SHorizontalBox)
						+ SHorizontalBox::Slot().FillWidth(1)
						[
							SNew(SVerticalBox)
							+ SVerticalBox::Slot().AutoHeight()[Label(LOCTEXT("PacksTitle", "Add-ons"), 15, true, FLinearColor::White)]
							+ SVerticalBox::Slot().AutoHeight().Padding(0, 3, 0, 0)[Label(LOCTEXT("PacksMore", "More worlds and models. They stay when robosim is updated, and a download goes on when this window closes."), 9, false, Ink)]
						]
						+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Top)[IconButton(FString(TEXT("x")), TEXT("PacksClose"), LOCTEXT("PacksCloseTip", "Close"), [E] { E->bPacks = false; })]
					]
					+ SVerticalBox::Slot().FillHeight(1)[SNew(SScrollBox) + SScrollBox::Slot()[SAssignNew(PackRows, SVerticalBox)]]
				]
			]
		];
}

void SRobosimEditor::ListPacks()
{
	FRobosimEditor* E = Editor.Pin().Get();
	PackRows->ClearChildren();
	for (const FRobosimEditor::FPack& P : E->Packs)
	{
		using EPack = FRobosimEditor::EPack;
		const auto Is = [E, Name = P.Name](EPack A, EPack B) { return [E, Name, A, B] { const auto* Now = E->PackOf(Name); return Now && (Now->State == A || Now->State == B); }; };
		FString Needs;
		for (const FString& Other : P.Needs)
			if (const auto* O = E->PackOf(Other)) Needs += (Needs.IsEmpty() ? TEXT("With: ") : TEXT(", ")) + O->Title;
		PackRows->AddSlot().AutoHeight().Padding(0, 0, 0, 8)
		[
			SNew(SBorder).BorderImage(CardBrush()).Padding(FMargin(10, 8))
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 14, 0)[SNew(SBox).WidthOverride(112).HeightOverride(66)[Cover(P.Picture, P.Worlds.Num() ? TEXT("map") : TEXT("trees"), 4)]]
				+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)
				[
					SNew(SVerticalBox)
					+ SVerticalBox::Slot().AutoHeight()[Label(FText::FromString(P.Title), 11, true, FLinearColor::White)]
					+ SVerticalBox::Slot().AutoHeight()[SNew(STextBlock).Text(FText::FromString(P.About)).Font(Font(9)).ColorAndOpacity(Ink).AutoWrapText(true)]
					+ SVerticalBox::Slot().AutoHeight()[SNew(STextBlock).Font(Font(8)).AutoWrapText(true)
						.Text_Lambda([E, Name = P.Name, Needs] { const auto* Now = E->PackOf(Name); return FText::FromString(Now && Now->Error.Len() ? Now->Error : Needs); })
						.ColorAndOpacity_Lambda([E, Name = P.Name] { const auto* Now = E->PackOf(Name); return FSlateColor(Now && Now->Error.Len() ? FLinearColor(1, 0.35f, 0.25f) : Faint); })]
				]
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(14, 0, 0, 0)
				[
					SNew(SBox).WidthOverride(170)
					[
						SNew(SVerticalBox)
						+ SVerticalBox::Slot().AutoHeight()
						[
							SNew(SButton).ButtonStyle(&ButtonStyle()).ContentPadding(FMargin(10, 6)).IsFocusable(false).Tag(FName(TEXT("Pack_") + P.Name)).HAlign(HAlign_Center)
							.Visibility(When(Is(EPack::Away, EPack::Old))).OnClicked_Lambda([E, Name = P.Name] { E->Pack(TEXT("add"), Name); return FReply::Handled(); })
							[SNew(STextBlock).Font(Font(10, true)).ColorAndOpacity(Ink).Text_Lambda([E, Name = P.Name] { return PackSays(E, Name); })]
						]
						+ SVerticalBox::Slot().AutoHeight()[SNew(SBox).Visibility(When(Is(EPack::Coming, EPack::Coming)))[PackState(P.Name)]]
						+ SVerticalBox::Slot().AutoHeight()
						[
							SNew(SHorizontalBox).Visibility(When(Is(EPack::Here, EPack::Here)))
							+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center).HAlign(HAlign_Center)[Label(LOCTEXT("PackHereToo", "Installed"), 10, true, Ink)]
							+ SHorizontalBox::Slot().AutoWidth()[IconButton(FString(TEXT("trash-2")), *(TEXT("PackRemove_") + P.Name), LOCTEXT("PackRemoveTip", "Delete it from the disk"), [E, Name = P.Name] { E->Pack(TEXT("remove"), Name); })]
						]
					]
				]
			]
		];
	}
}

#undef LOCTEXT_NAMESPACE
