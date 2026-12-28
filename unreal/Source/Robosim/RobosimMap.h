#pragma once

#include "Components/SceneCaptureComponent2D.h"
#include "CoreMinimal.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Styling/SlateBrush.h"
#include "UObject/StrongObjectPtr.h"
#include "Widgets/SLeafWidget.h"

class FRobosimEditor;

/**
 * The world from straight above, north at the top: a picture without perspective, drawn anew when the map moves and twice a second,
 * and over it the vehicles, their ways and the radio links.
 */
class SRobosimMap : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SRobosimMap) {}
	SLATE_END_ARGS()

	void Construct(const FArguments&, TSharedRef<FRobosimEditor> InEditor);
	virtual ~SRobosimMap() override;
	virtual FVector2D ComputeDesiredSize(float) const override { return FVector2D(100, 100); }
	virtual void Tick(const FGeometry& Geometry, const double Time, const float DeltaSeconds) override;
	virtual int32 OnPaint(const FPaintArgs& Args, const FGeometry& Geometry, const FSlateRect& Rect, FSlateWindowElementList& Out, int32 Layer, const FWidgetStyle& Style, bool bEnabled) const override;
	virtual FReply OnMouseButtonDown(const FGeometry& Geometry, const FPointerEvent& Event) override;
	virtual FReply OnMouseButtonUp(const FGeometry& Geometry, const FPointerEvent& Event) override;
	virtual FReply OnMouseButtonDoubleClick(const FGeometry& Geometry, const FPointerEvent& Event) override;
	virtual FReply OnMouseMove(const FGeometry& Geometry, const FPointerEvent& Event) override;
	virtual FReply OnMouseWheel(const FGeometry& Geometry, const FPointerEvent& Event) override;
	virtual void OnMouseLeave(const FPointerEvent& Event) override;

	void Zoom(double Steps);
	void Everything(); // all of the world that has models
	bool bFollow = true; // the selected vehicle stays in the middle
	/** Pictures taken so far. */
	int32 Pictures() const { return Shots; }

private:
	FVector2D ToMap(const FGeometry& Geometry, const FVector& Point) const;
	FVector ToWorld(const FGeometry& Geometry, const FVector2D& Local) const;
	bool Ground(const FVector& Under, FVector& Out) const;
	FString ModelAt(const FVector& Point) const; // the smallest whose box is there
	void Shoot(const FVector2D& Size);
	void Frame(const FBox2D& Box);
	int32 PlanStop(const FGeometry& Geometry, const FVector2D& Local) const; // of the mission that is drawn

	TWeakPtr<FRobosimEditor> Editor;
	TStrongObjectPtr<UTextureRenderTarget2D> Target;
	TWeakObjectPtr<USceneCaptureComponent2D> Capture;
	FSlateBrush Brush;
	FVector2D Center = FVector2D::ZeroVector; // cm, as in Unreal: x east, y south
	double Scale = 20;                        // cm for each unit of the screen
	FVector2D ShotCenter = FVector2D::ZeroVector, ShotSize = FVector2D::ZeroVector; // what the picture shows
	double ShotAt = 0, Top = 0, ListedAt = 0;
	int32 Settle = 0, Shots = 0;
	TArray<FString> Vehicles;
	FString World;
	TOptional<FVector2D> Mouse, Held;
	bool bDragged = false, bNew = false;
};
