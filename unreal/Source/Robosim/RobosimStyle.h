#pragma once

#include "CoreMinimal.h"
#include "Styling/CoreStyle.h"
#include "Styling/SlateTypes.h"
#include "Widgets/DeclarativeSyntaxSupport.h"
#include "Widgets/IToolTip.h"
#include "Widgets/SWidget.h"

/** What all panels share: colours, letters, buttons, icons and pictures from files. */
namespace RobosimUi
{
	inline const FLinearColor Accent(1.f, 0.36f, 0.03f);
	inline const FLinearColor Ink(0.78f, 0.80f, 0.84f), Faint(0.32f, 0.35f, 0.40f);
	inline const FLinearColor Red(0.90f, 0.06f, 0.06f), Green(0.12f, 0.62f, 0.05f), Blue(0.05f, 0.22f, 1.f);
	inline const FLinearColor Good(0.10f, 0.70f, 0.22f), Middling(1.f, 0.62f, 0.05f);

	const FSlateBrush* Panel();
	const FSlateBrush* White();
	const FSlateBrush* CardBrush();
	const FSlateBrush* Shade();
	const FSlateBrush* Bar(); // the line at the top

	FSlateFontInfo Font(int32 Size = 10, bool bBold = false);
	const FButtonStyle& ButtonStyle();
	const FButtonStyle& FlatStyle(); // seen only under the mouse
	const FButtonStyle& AccentStyle();
	const FButtonStyle& TileStyle();
	const FTableRowStyle& RowStyle();
	const FTableRowStyle& TileRowStyle();
	const FEditableTextBoxStyle& TextStyle();

	TSharedPtr<IToolTip> Hint(const FText& Text); // what a widget says under a resting mouse
	TSharedRef<SWidget> Label(const FText& Text, int32 Size = 10, bool bBold = false, FLinearColor Color = Ink);
	TSharedRef<SWidget> Button(const TAttribute<FText>& Text, const FText& Tip, TFunction<void()> Action, TAttribute<bool> Enabled = true, TAttribute<bool> On = false, bool bSmall = false);

	/** A picture of assets/ui/icons, white; null when there is none of this name. */
	const FSlateBrush* Icon(const FString& Name);
	TSharedRef<SWidget> IconImage(const TAttribute<FString>& Name, float Size = 16, const TAttribute<FSlateColor>& Color = FSlateColor(Ink));
	/** A button with an icon. `Name` is not shown: scripts and tests find it by that, and the tip begins with it. `Text` stands beside the icon when given. */
	TSharedRef<SWidget> IconButton(const TAttribute<FString>& Icon, const FString& Name, const FText& Tip, TFunction<void()> Action, TAttribute<bool> Enabled = true,
		TAttribute<bool> On = false, const TAttribute<FText>& Text = FText(), float Size = 17);
	/** A part of a panel that opens and closes by a click on its heading. */
	TSharedRef<SWidget> Section(const FString& Icon, const FText& Title, TSharedRef<SWidget> Content, bool bOpen = true);

	/** A picture file as a brush, loaded when it is asked for the first time; null when it cannot be read. */
	const FSlateBrush* Picture(const FString& File, float Corner = 5);
	/** A picture that fills its place, or an icon when there is none. */
	TSharedRef<SWidget> Cover(const FString& File, const FString& Instead, float Corner = 5);
	FText SizeOfFile(double Bytes); // 120 MB, 1.2 GB
	/** Where the pictures of the panels are: .../assets/ui */
	FString UiFolder();
	TArray<FString> ResourceFolders();
	FString UserFolder(); // ~/robosim

	/** "a=1 b=\"two words\"" in its order. */
	TArray<TPair<FString, FString>> ParseWords(const FString& All);
	TAttribute<EVisibility> When(TFunction<bool()> Is);
}
