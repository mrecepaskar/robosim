#pragma once

#include "Input/DragAndDrop.h"
#include "RobosimEditor.h"
#include "RobosimStyle.h"
#include "Widgets/Layout/SBorder.h"

/** A model on its way from the library into the scene. */
class FAssetDrag : public FDragDropOperation
{
public:
	DRAG_DROP_OPERATOR_TYPE(FAssetDrag, FDragDropOperation)
	TSharedPtr<FRobosimEditor::FAsset> Asset;
	static TSharedRef<FAssetDrag> New(TSharedPtr<FRobosimEditor::FAsset> Asset)
	{
		TSharedRef<FAssetDrag> Drag = MakeShared<FAssetDrag>();
		Drag->Asset = Asset;
		Drag->Construct();
		return Drag;
	}
	virtual TSharedPtr<SWidget> GetDefaultDecorator() const override
	{
		return SNew(SBorder).BorderImage(RobosimUi::Panel()).Padding(FMargin(10, 6))[RobosimUi::Label(FText::FromString(Asset->Title), 10, true)];
	}
};
