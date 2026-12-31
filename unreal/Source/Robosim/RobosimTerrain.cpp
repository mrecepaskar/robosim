// Draws the ground of a heightmap: square tiles, each in several levels of detail.
#include "RobosimWorld.h"

#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "Engine/Texture2DArray.h"
#include "ImageUtils.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "MeshDescription.h"
#include "StaticMeshAttributes.h"
#include "StaticMeshResources.h"

namespace
{
	constexpr int32 TileCells = 64;
	constexpr int32 Levels = 4;
	constexpr int32 MaxLayers = 4;

	struct FGround
	{
		const rs_heightmap& Map;
		double StepX, StepY; // metres
		explicit FGround(const rs_heightmap& InMap)
			: Map(InMap), StepX(InMap.size[0] / (InMap.columns - 1)), StepY(InMap.size[1] / (InMap.rows - 1)) {}

		float Height(int32 X, int32 Y) const
		{
			X = FMath::Clamp(X, 0, int32(Map.columns) - 1);
			Y = FMath::Clamp(Y, 0, int32(Map.rows) - 1);
			return Map.heights[size_t(Y) * Map.columns + X];
		}
		// In Unreal's frame: y is mirrored.
		FVector3f Normal(int32 X, int32 Y) const
		{
			const double Dx = (Height(X + 1, Y) - Height(X - 1, Y)) / (2 * StepX), Dy = (Height(X, Y + 1) - Height(X, Y - 1)) / (2 * StepY);
			return FVector3f(-Dx, Dy, 1).GetSafeNormal();
		}
	};

	void FillTile(FMeshDescription& Out, const FGround& G, int32 FirstX, int32 FirstY, int32 CellsX, int32 CellsY, int32 Every)
	{
		FStaticMeshAttributes Attributes(Out);
		Attributes.Register();
		TVertexAttributesRef<FVector3f> Positions = Attributes.GetVertexPositions();
		TVertexInstanceAttributesRef<FVector3f> Normals = Attributes.GetVertexInstanceNormals(), Tangents = Attributes.GetVertexInstanceTangents();
		TVertexInstanceAttributesRef<float> Signs = Attributes.GetVertexInstanceBinormalSigns();
		TVertexInstanceAttributesRef<FVector2f> Uvs = Attributes.GetVertexInstanceUVs();
		const FPolygonGroupID Group = Out.CreatePolygonGroup();
		Attributes.GetPolygonGroupMaterialSlotNames()[Group] = TEXT("Ground");

		// One more row of points around the tile hangs down and hides the gaps
		// between neighbours that have another level of detail.
		const int32 Nx = FMath::DivideAndRoundUp(CellsX, Every), Ny = FMath::DivideAndRoundUp(CellsY, Every);
		const float Skirt = 100.f * float(FMath::Max(G.StepX, G.StepY)) * Every;
		TArray<FVertexInstanceID> Corners;
		Corners.Reserve((Nx + 3) * (Ny + 3));
		for (int32 J = -1; J <= Ny + 1; ++J)
			for (int32 I = -1; I <= Nx + 1; ++I)
			{
				const int32 Ci = FMath::Clamp(I, 0, Nx), Cj = FMath::Clamp(J, 0, Ny);
				const int32 X = FirstX + FMath::Min(Ci * Every, CellsX), Y = FirstY + FMath::Min(Cj * Every, CellsY);
				const bool bHangs = Ci != I || Cj != J;
				const FVertexID Vertex = Out.CreateVertex();
				Positions[Vertex] = FVector3f(100 * X * G.StepX, -100 * Y * G.StepY, 100 * G.Height(X, Y) - (bHangs ? Skirt : 0));
				const FVertexInstanceID Corner = Out.CreateVertexInstance(Vertex);
				const FVector3f Normal = G.Normal(X, Y);
				Normals[Corner] = Normal;
				Tangents[Corner] = (FVector3f(1, 0, 0) - Normal * Normal.X).GetSafeNormal();
				Signs[Corner] = 1;
				Uvs.Set(Corner, 0, FVector2f(X, Y) / 64.f);
				Corners.Add(Corner);
			}
		const int32 Row = Nx + 3;
		for (int32 J = 0; J < Ny + 2; ++J)
			for (int32 I = 0; I < Nx + 2; ++I)
			{
				// Split like the cells of the physics, from (x, y) to (x + 1, y + 1).
				const FVertexInstanceID A = Corners[J * Row + I], B = Corners[J * Row + I + 1], C = Corners[(J + 1) * Row + I + 1], D = Corners[(J + 1) * Row + I];
				Out.CreateTriangle(Group, {A, B, C});
				Out.CreateTriangle(Group, {A, C, D});
			}
	}
}

UTexture2DArray* ARobosimWorld::LoadPictures(const FString& Folder, const TCHAR* Kind, bool bColor)
{
	const EGammaSpace Gamma = bColor ? EGammaSpace::sRGB : EGammaSpace::Linear;
	TArray<FImage> Images;
	for (int32 I = 0; I < 64; ++I)
	{
		const FString File = Folder / FString::Printf(TEXT("%d_%s.png"), I, Kind);
		if (!FPaths::FileExists(File)) break;
		FImage Image;
		if (!FImageUtils::LoadImage(*File, Image)) return nullptr;
		if (!bColor) Image.GammaSpace = EGammaSpace::Linear;
		Image.ChangeFormat(ERawImageFormat::BGRA8, Gamma);
		if (Images.Num() && (Image.SizeX != Images[0].SizeX || Image.SizeY != Images[0].SizeY))
		{
			ROBOSIM_LOG(Warning, TEXT("%s has another size than the pictures before it"), *File);
			return nullptr;
		}
		Images.Add(MoveTemp(Image));
	}
	if (Images.IsEmpty()) return nullptr;
	UTexture2DArray* Texture = UTexture2DArray::CreateTransient(Images[0].SizeX, Images[0].SizeY, Images.Num(), PF_B8G8R8A8);
	Texture->SRGB = bColor;
	Texture->AddressX = Texture->AddressY = TextureAddress::TA_Wrap;
	TIndirectArray<FTexture2DMipMap>& Mips = Texture->GetPlatformData()->Mips;
	for (int32 Level = 0;; ++Level)
	{
		if (Level) Mips.Add(new FTexture2DMipMap(Images[0].SizeX, Images[0].SizeY, Images.Num()));
		FTexture2DMipMap& Mip = Mips[Level];
		const int64 Bytes = Images[0].RawData.Num();
		Mip.BulkData.Lock(LOCK_READ_WRITE);
		uint8* To = static_cast<uint8*>(Mip.BulkData.Realloc(Bytes * Images.Num()));
		for (int32 I = 0; I < Images.Num(); ++I) FMemory::Memcpy(To + Bytes * I, Images[I].RawData.GetData(), Bytes);
		Mip.BulkData.Unlock();
		if (Images[0].SizeX <= 1 && Images[0].SizeY <= 1) break;
		for (FImage& Image : Images)
		{
			FImage Half;
			Image.ResizeTo(Half, FMath::Max(Image.SizeX / 2, 1), FMath::Max(Image.SizeY / 2, 1), ERawImageFormat::BGRA8, Gamma);
			Image = MoveTemp(Half);
		}
	}
	for (FTexture2DMipMap& Mip : Mips) Mip.BulkData.SetBulkDataFlags(BULKDATA_SingleUse);
	Texture->UpdateResource();
	return Texture;
}

USceneComponent* ARobosimWorld::BuildTerrain(const rs_visual& V)
{
	const double Started = FPlatformTime::Seconds();
	char Err[512] = "";
	const rs_heightmap* Map = Api.rs_heightmap_load(Runner->World(), V.id, Err, sizeof Err);
	if (!Map)
	{
		ROBOSIM_LOG(Warning, TEXT("Cannot read the ground: %s"), UTF8_TO_TCHAR(Err));
		return nullptr;
	}

	UMaterialInstanceDynamic* Material = UMaterialInstanceDynamic::Create(TerrainMaterial, this);
	const int32 Count = FMath::Min(int32(Map->layer_count), MaxLayers);
	if (int32(Map->layer_count) > MaxLayers) ROBOSIM_LOG(Warning, TEXT("Only %d of %d ground images are drawn"), MaxLayers, int32(Map->layer_count));
	FLinearColor HasNormal(0, 0, 0, 0);
	for (int32 I = 0; I < Count; ++I)
	{
		const rs_ground_layer& L = Map->layers[I];
		if (UTexture2D* Color = LoadTexture(UTF8_TO_TCHAR(L.diffuse), true)) Material->SetTextureParameterValue(*FString::Printf(TEXT("C%d"), I), Color);
		if (UTexture2D* Normal = *L.normal ? LoadTexture(UTF8_TO_TCHAR(L.normal), false) : nullptr)
		{
			Material->SetTextureParameterValue(*FString::Printf(TEXT("B%d"), I), Normal);
			HasNormal.Component(I) = 1;
		}
		Material->SetVectorParameterValue(*FString::Printf(TEXT("Layer%d"), I),
			FLinearColor(L.size > 0 ? L.size : 10, L.min_height, L.fade, L.slope));
	}
	if (UTexture2D* Photo = *Map->photo ? LoadTexture(UTF8_TO_TCHAR(Map->photo), true) : nullptr)
	{
		Material->SetTextureParameterValue(TEXT("Photo"), Photo);
		// Where the picture lies: its north-west corner and its size, in metres.
		Material->SetVectorParameterValue(TEXT("PhotoPlace"), FLinearColor(Map->offset[0] - Map->size[0] / 2,
			-(Map->offset[1] + Map->size[1] / 2), Map->size[0], Map->size[1]));
	}
	if (*Map->fields)
	{
		const FString File = UTF8_TO_TCHAR(Map->fields), Folder = FPaths::GetPath(File);
		UTexture2D *Where = LoadTexture(File, false), *What = LoadTexture(Folder / TEXT("data.png"), false);
		UTexture2DArray *Colours = LoadPictures(Folder, TEXT("colour"), true), *Forms = LoadPictures(Folder, TEXT("shape"), false);
		if (Where && What && Colours && Forms)
		{
			Material->SetTextureParameterValue(TEXT("FieldMap"), Where);
			Material->SetTextureParameterValue(TEXT("FieldData"), What);
			Material->SetTextureParameterValue(TEXT("CropColour"), Colours);
			Material->SetTextureParameterValue(TEXT("CropShape"), Forms);
			Material->SetVectorParameterValue(TEXT("FieldPlace"), FLinearColor(Map->field_place[0], -Map->field_place[1], Map->field_place[2], Where->GetSizeX()));
		}
	}
	Material->SetVectorParameterValue(TEXT("HasNormal"), HasNormal);
	Material->SetScalarParameterValue(TEXT("Count"), Count);
	Material->SetScalarParameterValue(TEXT("Base"), 0);

	USceneComponent* Root = NewObject<USceneComponent>(this);
	Root->SetMobility(EComponentMobility::Movable);
	Root->SetupAttachment(RootComponent);
	Root->RegisterComponent();
	const FGround G(*Map);
	int32 Tiles = 0;
	for (int32 Y = 0; Y + 1 < int32(Map->rows); Y += TileCells)
		for (int32 X = 0; X + 1 < int32(Map->columns); X += TileCells)
		{
			const int32 CellsX = FMath::Min(TileCells, int32(Map->columns) - 1 - X), CellsY = FMath::Min(TileCells, int32(Map->rows) - 1 - Y);
			TArray<FMeshDescription> Details;
			Details.SetNum(Levels);
			TArray<const FMeshDescription*> Pointers;
			for (int32 L = 0; L < Levels; ++L)
			{
				FillTile(Details[L], G, X, Y, CellsX, CellsY, 1 << L);
				Pointers.Add(&Details[L]);
			}
			UStaticMesh* Mesh = NewObject<UStaticMesh>(this);
			Mesh->GetStaticMaterials().Add(FStaticMaterial(Material, TEXT("Ground")));
			Mesh->GetStaticMaterials().Last().UVChannelData = FMeshUVChannelInfo(1.f);
			UStaticMesh::FBuildMeshDescriptionsParams Params;
			Params.bBuildSimpleCollision = false;
			Params.bFastBuild = true;
			Params.bCommitMeshDescription = false;
#if WITH_EDITOR
			Params.bMarkPackageDirty = false;
#endif
			Mesh->BuildFromMeshDescriptions(Pointers, Params);
			// Share of the screen's height below which the next level is drawn.
			static const float Sizes[Levels] = {1.f, 0.9f, 0.42f, 0.2f};
			for (int32 L = 0; L < Levels; ++L) Mesh->GetRenderData()->ScreenSize[L].Default = Sizes[L];

			UStaticMeshComponent* Tile = NewObject<UStaticMeshComponent>(this);
			Tile->SetMobility(EComponentMobility::Movable);
			Tile->SetupAttachment(Root);
			Tile->SetStaticMesh(Mesh);
			Tile->SetRelativeLocation(FVector(Map->offset[0] - Map->size[0] / 2, -(Map->offset[1] - Map->size[1] / 2), Map->offset[2]) * 100);
			Tile->SetCollisionEnabled(ECollisionEnabled::NoCollision);
			Tile->RegisterComponent();
			++Tiles;
		}
	ROBOSIM_LOG(Display, TEXT("Ground of %u x %u points in %d tiles, %d images, %s, %.1f s"),
		Map->columns, Map->rows, Tiles, Count, *Map->photo ? TEXT("a photo") : TEXT("no photo"), FPlatformTime::Seconds() - Started);
	Api.rs_heightmap_free(Map);
	return Root;
}
