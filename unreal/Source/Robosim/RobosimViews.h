#pragma once

#include "CoreMinimal.h"
#include "Styling/SlateBrush.h"
#include "UObject/GCObject.h"
#include "robosim/core.h"

class ARobosimWorld;
class ULineBatchComponent;
class UTexture2D;

/** The topics of the simulation, and views of some of them: pictures, text, and LiDAR points in the scene. */
class FRobosimViews : public FGCObject
{
public:
	explicit FRobosimViews(ARobosimWorld& InRobots);
	virtual ~FRobosimViews() override;

	struct FTopic { FString Name, Type; };
	struct FView
	{
		FString Topic, Type, Text;
		int32 Kind = RS_VIEW_NOTHING;
		double Rate = 0;
		FVector2D Size = FVector2D::ZeroVector; // of the picture
		FSlateBrush Brush;

		rs_view* Handle = nullptr;
		TObjectPtr<UTexture2D> Texture;
		TObjectPtr<ULineBatchComponent> Points;
		uint64 Messages = 0;
		double Changed = 0;
	};
	static constexpr int32 MaxViews = 4;

	const TArray<TSharedPtr<FTopic>>& Topics() const { return Known; }
	const TArray<TSharedPtr<FView>>& Views() const { return Open; }
	bool IsOpen(const FString& Topic) const;
	/** Opens a view, or closes it when there is one. Returns what went wrong. */
	FString Toggle(const FString& Topic);
	void CloseAll();
	/** Call every frame. The list is only kept up to date while somebody looks at it. */
	void Tick(bool bListShown);

	virtual void AddReferencedObjects(FReferenceCollector& Collector) override;
	virtual FString GetReferencerName() const override { return TEXT("FRobosimViews"); }

private:
	void Close(FView& View);
	void ShowPicture(FView& View, const rs_view_data& Data);
	void ShowPoints(FView& View, const rs_view_data& Data);

	TWeakObjectPtr<ARobosimWorld> Robots;
	TArray<TSharedPtr<FTopic>> Known;
	TArray<TSharedPtr<FView>> Open;
	double NextList = 0;
};
