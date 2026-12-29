#include "RobosimStyle.h"

#include "Brushes/SlateColorBrush.h"
#include "Brushes/SlateImageBrush.h"
#include "Brushes/SlateRoundedBoxBrush.h"
#include "Engine/Texture2D.h"
#include "ImageUtils.h"
#include "Misc/Paths.h"
#include "Widgets/Images/SImage.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScaleBox.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/SToolTip.h"
#include "Widgets/Text/STextBlock.h"

namespace RobosimUi
{
	const FSlateBrush* Panel() { static const FSlateRoundedBoxBrush B(FLinearColor(0.012f, 0.014f, 0.018f, 0.93f), 8.f); return &B; }
	TSharedPtr<IToolTip> Hint(const FText& Text)
	{
		static const FSlateRoundedBoxBrush B(FLinearColor(0.045f, 0.05f, 0.062f), 5.f, FLinearColor(0.12f, 0.13f, 0.16f), 1.f);
		if (Text.IsEmpty()) return nullptr;
		return SNew(SToolTip).Text(Text).BorderImage(&B).TextMargin(FMargin(9, 6))
		[
			SNew(STextBlock).Text(Text).Font(Font(9)).ColorAndOpacity(Ink).WrapTextAt(360)
		];
	}

	const FSlateBrush* White() { static const FSlateRoundedBoxBrush B(FLinearColor::White, 4.f); return &B; }
	const FSlateBrush* CardBrush() { static const FSlateRoundedBoxBrush B(FLinearColor(0.03f, 0.034f, 0.042f, 1.f), 5.f); return &B; }
	const FSlateBrush* Shade() { static const FSlateColorBrush B(FLinearColor(0, 0, 0, 0.55f)); return &B; }
	const FSlateBrush* Bar() { static const FSlateColorBrush B(FLinearColor(0.012f, 0.014f, 0.018f, 0.96f)); return &B; }

	FSlateFontInfo Font(int32 Size, bool bBold) { return FCoreStyle::GetDefaultFontStyle(bBold ? "Bold" : "Regular", Size); }

	namespace
	{
		FButtonStyle Colours(const FLinearColor& Normal, const FLinearColor& Hovered, const FLinearColor& Pressed, const FLinearColor& Disabled, float Corner = 5)
		{
			return FButtonStyle().SetNormal(FSlateRoundedBoxBrush(Normal, Corner)).SetHovered(FSlateRoundedBoxBrush(Hovered, Corner)).SetPressed(FSlateRoundedBoxBrush(Pressed, Corner))
				.SetDisabled(FSlateRoundedBoxBrush(Disabled, Corner)).SetNormalPadding(0).SetPressedPadding(0);
		}
	}

	const FButtonStyle& ButtonStyle()
	{
		static const FButtonStyle Style = Colours(FLinearColor(0.045f, 0.05f, 0.062f), FLinearColor(0.085f, 0.095f, 0.115f), FLinearColor(0.025f, 0.03f, 0.036f), FLinearColor(0.02f, 0.023f, 0.028f));
		return Style;
	}
	const FButtonStyle& FlatStyle()
	{
		static const FButtonStyle Style = Colours(FLinearColor::Transparent, FLinearColor(0.07f, 0.078f, 0.095f), FLinearColor(0.03f, 0.034f, 0.042f), FLinearColor::Transparent);
		return Style;
	}
	const FButtonStyle& AccentStyle()
	{
		static const FButtonStyle Style = Colours(FLinearColor(0.80f, 0.24f, 0.012f), FLinearColor(1.f, 0.34f, 0.03f), FLinearColor(0.55f, 0.16f, 0.01f), FLinearColor(0.10f, 0.05f, 0.03f), 7);
		return Style;
	}
	const FButtonStyle& TileStyle()
	{
		static const FButtonStyle Style = Colours(FLinearColor(0.022f, 0.025f, 0.032f), FLinearColor(0.055f, 0.062f, 0.078f), FLinearColor(0.03f, 0.034f, 0.042f), FLinearColor(0.02f, 0.023f, 0.028f), 7);
		return Style;
	}

	namespace
	{
		FTableRowStyle Rows(const FSlateBrush& None, const FSlateBrush& Over, const FSlateBrush& Chosen)
		{
			FTableRowStyle S = FCoreStyle::Get().GetWidgetStyle<FTableRowStyle>("TableView.Row");
			S.SetEvenRowBackgroundBrush(None).SetOddRowBackgroundBrush(None);
			S.SetEvenRowBackgroundHoveredBrush(Over).SetOddRowBackgroundHoveredBrush(Over);
			S.SetActiveBrush(Chosen).SetActiveHoveredBrush(Chosen).SetInactiveBrush(Chosen).SetInactiveHoveredBrush(Chosen);
			S.SetSelectorFocusedBrush(FSlateColorBrush(FLinearColor::Transparent));
			S.SetTextColor(Ink).SetSelectedTextColor(FLinearColor::White);
			return S;
		}
	}
	const FTableRowStyle& RowStyle()
	{
		static const FTableRowStyle Style = Rows(FSlateColorBrush(FLinearColor::Transparent), FSlateRoundedBoxBrush(FLinearColor(0.05f, 0.056f, 0.07f), 4.f), FSlateRoundedBoxBrush(Accent * 0.45f, 4.f));
		return Style;
	}
	const FTableRowStyle& TileRowStyle()
	{
		static const FTableRowStyle Style = Rows(FSlateColorBrush(FLinearColor::Transparent), FSlateRoundedBoxBrush(FLinearColor(0.06f, 0.068f, 0.085f), 6.f), FSlateRoundedBoxBrush(Accent * 0.45f, 6.f));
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

	TSharedRef<SWidget> Label(const FText& Text, int32 Size, bool bBold, FLinearColor Color)
	{
		return SNew(STextBlock).Text(Text).Font(Font(Size, bBold)).ColorAndOpacity(Color);
	}

	TSharedRef<SWidget> Button(const TAttribute<FText>& Text, const FText& Tip, TFunction<void()> Action, TAttribute<bool> Enabled, TAttribute<bool> On, bool bSmall)
	{
		return SNew(SButton).ButtonStyle(&ButtonStyle()).ContentPadding(bSmall ? FMargin(4, 4) : FMargin(12, 6)).IsFocusable(false).ToolTip(Hint(Tip))
			.HAlign(HAlign_Center).VAlign(VAlign_Center).IsEnabled(Enabled)
			.OnClicked_Lambda([Action = MoveTemp(Action)] { Action(); return FReply::Handled(); })
			[
				SNew(STextBlock).Text(Text).Font(bSmall ? Font(8) : Font(10, true))
				.ColorAndOpacity_Lambda([On, Enabled] { return FSlateColor(On.Get() ? Accent : Enabled.Get() ? Ink : Faint); })
			];
	}

	TSharedRef<SWidget> Cover(const FString& File, const FString& Instead, float Corner)
	{
		if (const FSlateBrush* B = Picture(File, Corner)) return SNew(SScaleBox).Stretch(EStretch::ScaleToFill).Clipping(EWidgetClipping::ClipToBounds)[SNew(SImage).Image(B)];
		return SNew(SBox).HAlign(HAlign_Center).VAlign(VAlign_Center)[IconImage(Instead, 30, FSlateColor(Faint))];
	}

	TArray<FString> ResourceFolders()
	{
		TArray<FString> Folders;
		FPlatformMisc::GetEnvironmentVariable(TEXT("GZ_SIM_RESOURCE_PATH")).ParseIntoArray(Folders, TEXT(":"));
		return Folders;
	}

	FString UserFolder()
	{
		const FString Other = FPlatformMisc::GetEnvironmentVariable(TEXT("ROBOSIM_USER")); // for tests
		return Other.IsEmpty() ? FPlatformMisc::GetEnvironmentVariable(TEXT("HOME")) / TEXT("robosim") : Other;
	}

	FString UiFolder()
	{
		static const FString Folder = []
		{
			for (const FString& One : ResourceFolders())
				if (One.EndsWith(TEXT("assets/models")) && FPaths::DirectoryExists(FPaths::GetPath(One) / TEXT("ui"))) return FPaths::ConvertRelativePathToFull(FPaths::GetPath(One) / TEXT("ui"));
			return FPaths::ConvertRelativePathToFull(FPaths::ProjectDir() / TEXT("../assets/ui"));
		}();
		return Folder;
	}

	const FSlateBrush* Icon(const FString& Name)
	{
		static TMap<FString, TSharedPtr<FSlateBrush>> All;
		if (Name.IsEmpty()) return nullptr;
		if (const TSharedPtr<FSlateBrush>* Known = All.Find(Name)) return Known->Get();
		const FString File = UiFolder() / TEXT("icons") / Name + TEXT(".svg");
		TSharedPtr<FSlateBrush> Made;
		if (FPaths::FileExists(File)) Made = MakeShared<FSlateVectorImageBrush>(File, FVector2f(24, 24));
		return All.Add(Name, Made).Get();
	}

	TSharedRef<SWidget> IconImage(const TAttribute<FString>& Name, float Size, const TAttribute<FSlateColor>& Color)
	{
		return SNew(SBox).WidthOverride(Size).HeightOverride(Size)[SNew(SImage).Image_Lambda([Name] { return Icon(Name.Get()); }).ColorAndOpacity(Color)];
	}

	TSharedRef<SWidget> IconButton(const TAttribute<FString>& Picture, const FString& Name, const FText& Tip, TFunction<void()> Action, TAttribute<bool> Enabled, TAttribute<bool> On,
		const TAttribute<FText>& Text, float Size)
	{
		const auto Color = [On, Enabled] { return FSlateColor(On.Get() ? Accent : Enabled.Get() ? Ink : FLinearColor(0.12f, 0.13f, 0.15f)); };
		const TSharedRef<SHorizontalBox> Row = SNew(SHorizontalBox) + SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[IconImage(Picture, Size, TAttribute<FSlateColor>::CreateLambda(Color))];
		if (Text.IsBound() || !Text.Get().IsEmpty())
			Row->AddSlot().AutoWidth().VAlign(VAlign_Center).Padding(6, 0, 1, 0)[SNew(STextBlock).Text(Text).Font(Font(10, true)).ColorAndOpacity_Lambda(Color)];
		FString Called; // "SaveModel" is for scripts, "Save model" for people
		for (const TCHAR C : Name) Called += Called.Len() && FChar::IsUpper(C) ? FString(TEXT(" ")) + FChar::ToLower(C) : FString(1, &C);
		return SNew(SButton).ButtonStyle(&FlatStyle()).ContentPadding(FMargin(7, 6)).IsFocusable(false).Tag(FName(Name)).IsEnabled(Enabled).HAlign(HAlign_Center).VAlign(VAlign_Center)
			.ToolTip(Hint(Tip.IsEmpty() ? FText::FromString(Called) : FText::FromString(Called + TEXT("\n") + Tip.ToString())))
			.OnClicked_Lambda([Action = MoveTemp(Action)] { Action(); return FReply::Handled(); })[Row];
	}

	TSharedRef<SWidget> Section(const FString& Picture, const FText& Title, TSharedRef<SWidget> Content, bool bOpen)
	{
		const TSharedRef<bool> Open = MakeShared<bool>(bOpen);
		return SNew(SBorder).BorderImage(CardBrush()).Padding(0)
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(SButton).ButtonStyle(&FlatStyle()).ContentPadding(FMargin(8, 6)).IsFocusable(false).Tag(FName(TEXT("Section_") + Title.ToString()))
				.OnClicked_Lambda([Open] { *Open = !*Open; return FReply::Handled(); })
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 7, 0)[IconImage(Picture, 14, FSlateColor(Accent))]
					+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)[Label(Title, 10, true)]
					+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
					[IconImage(TAttribute<FString>::CreateLambda([Open] { return FString(*Open ? TEXT("chevron-down") : TEXT("chevron-right")); }), 12, FSlateColor(Faint))]
				]
			]
			+ SVerticalBox::Slot().AutoHeight()
			[SNew(SBox).Padding(FMargin(10, 0, 10, 10)).Visibility_Lambda([Open] { return *Open ? EVisibility::Visible : EVisibility::Collapsed; })[Content]]
		];
	}

	const FSlateBrush* Picture(const FString& File, float Corner)
	{
		static TMap<FString, TSharedPtr<FSlateBrush>> All;
		if (File.IsEmpty()) return nullptr;
		if (const TSharedPtr<FSlateBrush>* Known = All.Find(File)) return Known->Get();
		TSharedPtr<FSlateBrush> Made;
		if (UTexture2D* Texture = FPaths::FileExists(File) ? FImageUtils::ImportFileAsTexture2D(File) : nullptr)
		{
			Texture->AddToRoot(); // brushes keep nothing alive
			Made = MakeShared<FSlateBrush>();
			Made->SetResourceObject(Texture);
			Made->ImageSize = FVector2f(Texture->GetSizeX(), Texture->GetSizeY());
			Made->DrawAs = ESlateBrushDrawType::RoundedBox;
			Made->OutlineSettings = FSlateBrushOutlineSettings(FVector4(Corner, Corner, Corner, Corner), FSlateColor(FLinearColor::Transparent), 0);
			Made->OutlineSettings.RoundingType = ESlateBrushRoundingType::FixedRadius;
		}
		return All.Add(File, Made).Get();
	}

	/** "a=1 b=\"two words\"" in its order. */
	TArray<TPair<FString, FString>> ParseWords(const FString& All)
	{
		TArray<TPair<FString, FString>> Out;
		for (int32 I = 0; I < All.Len(); )
		{
			while (I < All.Len() && All[I] == ' ') ++I;
			FString Key, Value;
			while (I < All.Len() && All[I] != '=' && All[I] != ' ') Key += All[I++];
			if (I < All.Len() && All[I] == '=')
			{
				const bool bQuoted = ++I < All.Len() && All[I] == '"';
				if (bQuoted) ++I;
				while (I < All.Len() && All[I] != (bQuoted ? '"' : ' ')) Value += All[I++];
				if (bQuoted) ++I;
			}
			if (!Key.IsEmpty()) Out.Emplace(Key, Value);
		}
		return Out;
	}

	TAttribute<EVisibility> When(TFunction<bool()> Is)
	{
		return TAttribute<EVisibility>::CreateLambda([Is = MoveTemp(Is)] { return Is() ? EVisibility::Visible : EVisibility::Collapsed; });
	}
}
