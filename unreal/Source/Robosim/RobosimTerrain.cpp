// Draws the ground of a heightmap: square tiles, each in several levels of detail.
#include "RobosimWorld.h"

#include "Async/ParallelFor.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "Engine/Texture2DArray.h"
#include "ImageUtils.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "MeshDescription.h"
#include "Misc/FileHelper.h"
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

// How steep the ground is, as one picture with its smaller copies: light on far hills does not change with the detail of their mesh.
static UTexture2D* Relief(const FGround& G)
{
	int32 X = G.Map.columns - 1, Y = G.Map.rows - 1;      // one pixel in the middle of each cell
	if (!FMath::IsPowerOfTwo(X) || !FMath::IsPowerOfTwo(Y)) return nullptr;
	TArray<FFloat16> Level;
	Level.SetNumUninitialized(int64(X) * Y * 2);
	ParallelFor(Y, [&](int32 J)
	{
		for (int32 I = 0; I < X; ++I)
		{
			const float A = G.Height(I, J), B = G.Height(I + 1, J), C = G.Height(I, J + 1), D = G.Height(I + 1, J + 1);
			Level[(int64(J) * X + I) * 2] = float((A + C - B - D) / (2 * G.StepX));      // as the normal: east, and south for Unreal
			Level[(int64(J) * X + I) * 2 + 1] = float((C + D - A - B) / (2 * G.StepY));
		}
	});
	UTexture2D* Texture = UTexture2D::CreateTransient(X, Y, PF_G16R16F);
	Texture->SRGB = false, Texture->NeverStream = true, Texture->AddressX = Texture->AddressY = TA_Clamp;
	TIndirectArray<FTexture2DMipMap>& Mips = Texture->GetPlatformData()->Mips;
	for (int32 N = 0;; ++N)
	{
		if (N) Mips.Add(new FTexture2DMipMap(X, Y, 1));
		Mips[N].BulkData.Lock(LOCK_READ_WRITE);
		FMemory::Memcpy(Mips[N].BulkData.Realloc(Level.Num() * sizeof(FFloat16)), Level.GetData(), Level.Num() * sizeof(FFloat16));
		Mips[N].BulkData.Unlock();
		if (X == 1 && Y == 1) break;
		const int32 W = FMath::Max(X / 2, 1), H = FMath::Max(Y / 2, 1);
		TArray<FFloat16> Half;
		Half.SetNumUninitialized(int64(W) * H * 2);
		for (int32 J = 0; J < H; ++J)
			for (int32 I = 0; I < W * 2; ++I)
			{
				const int32 U = I / 2 * 2, K = I % 2, U1 = FMath::Min(U + 1, X - 1), V = FMath::Min(J * 2, Y - 1), V1 = FMath::Min(J * 2 + 1, Y - 1);
				Half[(int64(J) * W) * 2 + I] = (Level[(int64(V) * X + U) * 2 + K].GetFloat() + Level[(int64(V) * X + U1) * 2 + K].GetFloat()
					+ Level[(int64(V1) * X + U) * 2 + K].GetFloat() + Level[(int64(V1) * X + U1) * 2 + K].GetFloat()) / 4;
			}
		Level = MoveTemp(Half), X = W, Y = H;
	}
	Texture->UpdateResource();
	return Texture;
}

// Four by four pixels in 8 bytes (colour) or 16 (and alpha), the formats BC1 and BC3 of graphics cards: a library of grounds takes a quarter of the memory.
static void PackBlock(const FColor* Block, uint8* To, bool bAlpha)
{
	if (bAlpha)
	{
		int32 Low = 255, High = 0;
		for (int32 I = 0; I < 16; ++I) Low = FMath::Min<int32>(Low, Block[I].A), High = FMath::Max<int32>(High, Block[I].A);
		uint64 Bits = 0;
		if (High > Low)
			for (int32 I = 0; I < 16; ++I)
			{
				const int32 Step = ((High - Block[I].A) * 14 + (High - Low)) / (2 * (High - Low));    // 0 the highest .. 7 the lowest
				Bits |= uint64(Step == 0 ? 0 : Step == 7 ? 1 : Step + 1) << (3 * I);
			}
		To[0] = High, To[1] = Low;
		for (int32 I = 0; I < 6; ++I) To[2 + I] = uint8(Bits >> (8 * I));
		To += 8;
	}
	// The line through the colours that they differ most along.
	FVector3f Mean(0), Spread(0);
	for (int32 I = 0; I < 16; ++I) Mean += FVector3f(Block[I].R, Block[I].G, Block[I].B) / 16;
	float C[6] = {};
	for (int32 I = 0; I < 16; ++I)
	{
		const FVector3f D = FVector3f(Block[I].R, Block[I].G, Block[I].B) - Mean;
		C[0] += D.X * D.X, C[1] += D.X * D.Y, C[2] += D.X * D.Z, C[3] += D.Y * D.Y, C[4] += D.Y * D.Z, C[5] += D.Z * D.Z;
	}
	FVector3f Axis(0.6f, 0.7f, 0.4f);
	for (int32 I = 0; I < 4; ++I)
	{
		Axis = FVector3f(C[0] * Axis.X + C[1] * Axis.Y + C[2] * Axis.Z, C[1] * Axis.X + C[3] * Axis.Y + C[4] * Axis.Z, C[2] * Axis.X + C[4] * Axis.Y + C[5] * Axis.Z);
		const float Long = Axis.GetAbsMax();
		if (Long < 1e-4f) break;
		Axis /= Long;
	}
	Axis = Axis.GetSafeNormal();
	float Low = 0, High = 0;
	for (int32 I = 0; I < 16; ++I)
	{
		const float Along = (FVector3f(Block[I].R, Block[I].G, Block[I].B) - Mean) | Axis;
		Low = FMath::Min(Low, Along), High = FMath::Max(High, Along);
	}
	const float Inset = (High - Low) / 24;
	const auto Pack = [](const FVector3f& V) { return uint16(FMath::Clamp(FMath::RoundToInt32(V.X * 31 / 255), 0, 31) << 11 | FMath::Clamp(FMath::RoundToInt32(V.Y * 63 / 255), 0, 63) << 5 | FMath::Clamp(FMath::RoundToInt32(V.Z * 31 / 255), 0, 31)); };
	const auto Open = [](uint16 V) { return FVector3f((V >> 11) * 255 / 31.f, (V >> 5 & 63) * 255 / 63.f, (V & 31) * 255 / 31.f); };
	uint16 A = Pack(Mean + Axis * (High - Inset)), B = Pack(Mean + Axis * (Low + Inset));
	if (A < B) Swap(A, B);
	uint32 Bits = 0;
	if (A != B)
	{
		const FVector3f First = Open(A), Way = Open(B) - First;
		static const uint32 Codes[4] = {0, 2, 3, 1};
		for (int32 I = 0; I < 16; ++I)
			Bits |= Codes[FMath::Clamp(FMath::RoundToInt32(3 * ((FVector3f(Block[I].R, Block[I].G, Block[I].B) - First) | Way) / Way.SizeSquared()), 0, 3)] << (2 * I);
	}
	FMemory::Memcpy(To, &A, 2), FMemory::Memcpy(To + 2, &B, 2), FMemory::Memcpy(To + 4, &Bits, 4);
}

UTexture2DArray* ARobosimWorld::LoadPictures(const FString& Folder, const TCHAR* Kind, bool bColor)
{
	// pictures.txt names them in their order, as paths from this folder: worlds share the library of grounds.
	TArray<FString> Listed;
	if (!FFileHelper::LoadFileToStringArray(Listed, *(Folder / TEXT("pictures.txt"))))
	{
		ROBOSIM_LOG(Warning, TEXT("There is no pictures.txt in %s"), *Folder);
		return nullptr;
	}
	Listed.RemoveAll([](const FString& Name) { return Name.TrimStartAndEnd().IsEmpty(); });
	const EGammaSpace Gamma = bColor ? EGammaSpace::sRGB : EGammaSpace::Linear;
	TArray<FImage> Images;
	Images.SetNum(Listed.Num());
	TAtomic<int32> Bad{INDEX_NONE};
	ParallelFor(Listed.Num(), [&](int32 I)
	{
		const FString Stem = Folder / Listed[I].TrimStartAndEnd();
		FImage &Image = Images[I], High;
		if (!FImageUtils::LoadImage(*(Stem + TEXT("_") + Kind + TEXT(".jpg")), Image) || (bColor && !FImageUtils::LoadImage(*(Stem + TEXT("_height.jpg")), High))) { Bad = I; return; }
		if (!bColor) Image.GammaSpace = EGammaSpace::Linear;
		Image.ChangeFormat(ERawImageFormat::BGRA8, Gamma);
		if (!bColor) return;
		High.GammaSpace = EGammaSpace::Linear;    // the height goes into the alpha of the colours
		High.ChangeFormat(ERawImageFormat::G8, EGammaSpace::Linear);
		if (High.SizeX != Image.SizeX || High.SizeY != Image.SizeY) { Bad = I; return; }
		TArrayView64<FColor> To = Image.AsBGRA8();
		for (int64 K = 0; K < To.Num(); ++K) To[K].A = High.RawData[K];
	});
	for (int32 I = 0; I < Images.Num() && Bad == INDEX_NONE; ++I)
		if (Images[I].SizeX != Images[0].SizeX || Images[I].SizeY != Images[0].SizeY || !FMath::IsPowerOfTwo(Images[I].SizeX) || !FMath::IsPowerOfTwo(Images[I].SizeY)) Bad = I;
	if (Bad != INDEX_NONE || Images.IsEmpty())
	{
		ROBOSIM_LOG(Warning, TEXT("Cannot use the %s picture of %s in %s"), Kind, Images.IsEmpty() ? TEXT("nothing") : *Listed[Bad], *Folder);
		return nullptr;
	}
	const int32 Bytes = bColor ? 16 : 8;     // of a block
	UTexture2DArray* Texture = UTexture2DArray::CreateTransient(Images[0].SizeX, Images[0].SizeY, Images.Num(), bColor ? PF_DXT5 : PF_DXT1);
	Texture->SRGB = bColor;
	Texture->AddressX = Texture->AddressY = TextureAddress::TA_Wrap;
	TIndirectArray<FTexture2DMipMap>& Mips = Texture->GetPlatformData()->Mips;
	for (int32 Level = 0;; ++Level)
	{
		const int32 X = Images[0].SizeX, Y = Images[0].SizeY, Bx = FMath::DivideAndRoundUp(X, 4), By = FMath::DivideAndRoundUp(Y, 4);
		if (Level) Mips.Add(new FTexture2DMipMap(X, Y, Images.Num()));
		FTexture2DMipMap& Mip = Mips[Level];
		const int64 Size = int64(Bx) * By * Bytes;
		Mip.BulkData.Lock(LOCK_READ_WRITE);
		uint8* To = static_cast<uint8*>(Mip.BulkData.Realloc(Size * Images.Num()));
		ParallelFor(Images.Num(), [&](int32 I)
		{
			const TArrayView64<FColor> From = Images[I].AsBGRA8();
			for (int32 J = 0; J < Bx * By; ++J)
			{
				FColor Block[16];
				for (int32 K = 0; K < 16; ++K) Block[K] = From[int64(FMath::Min(J / Bx * 4 + K / 4, Y - 1)) * X + FMath::Min(J % Bx * 4 + K % 4, X - 1)];
				PackBlock(Block, To + Size * I + int64(J) * Bytes, bColor);
			}
			if (X <= 1 && Y <= 1) return;
			FImage Half;
			Images[I].ResizeTo(Half, FMath::Max(X / 2, 1), FMath::Max(Y / 2, 1), ERawImageFormat::BGRA8, Gamma);
			Images[I] = MoveTemp(Half);
		});
		Mip.BulkData.Unlock();
		if (X <= 1 && Y <= 1) break;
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
			FieldMaterials.Add(Material);
			StripsSeen = 0;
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
	if (UTexture2D* Slopes = Relief(G))
	{
		Material->SetTextureParameterValue(TEXT("Relief"), Slopes);
		// As its points lie: the first row in the south, so that the picture counts north in Unreal's -y.
		Material->SetVectorParameterValue(TEXT("ReliefPlace"), FLinearColor(Map->offset[0] - Map->size[0] / 2, -(Map->offset[1] - Map->size[1] / 2), Map->size[0], -Map->size[1]));
	}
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
			const double Lower = FMath::Min(16 * Map->size[0] / (Map->columns - 1), 60.0); // cm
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

			// In a film the camera goes far and nobody waits for a picture: all ground stays as fine as it is, for a coarser one moves rocks and their shadows all at once.
			static const bool bFinest = FCString::Strifind(FCommandLine::Get(), TEXT("RobosimFollow=")) || FCString::Strifind(FCommandLine::Get(), TEXT("RobosimVideo="));
			UStaticMeshComponent* Tile = NewObject<UStaticMeshComponent>(this);
			Tile->SetMobility(EComponentMobility::Movable);
			Tile->SetupAttachment(Root);
			Tile->SetStaticMesh(Mesh);
			Tile->SetRelativeLocation(FVector(Map->offset[0] - Map->size[0] / 2, -(Map->offset[1] - Map->size[1] / 2), Map->offset[2]) * 100);
			Tile->SetCollisionEnabled(ECollisionEnabled::NoCollision);
			Tile->SetCastShadow(false);
			if (bFinest) Tile->SetForcedLodModel(1);
			Tile->RegisterComponent();
			// Its shadow is cast from a little lower: below a low sun each triangle that leans away from it would else darken itself, and a slope of snow comes out in steps.
			UStaticMeshComponent* Shade = NewObject<UStaticMeshComponent>(this);
			Shade->SetMobility(EComponentMobility::Movable);
			Shade->SetupAttachment(Root);
			Shade->SetStaticMesh(Mesh);
			Shade->SetRelativeLocation(Tile->GetRelativeLocation() - FVector(0, 0, Lower));
			Shade->SetCollisionEnabled(ECollisionEnabled::NoCollision);
			Shade->SetHiddenInGame(true);
			Shade->bCastHiddenShadow = true;
			Shade->bCastFarShadow = true; // or the shadow of a whole hill appears at once when the camera comes near enough
			if (bFinest) Shade->SetForcedLodModel(1);
			Shade->RegisterComponent();
			++Tiles;
		}
	ROBOSIM_LOG(Display, TEXT("Ground of %u x %u points in %d tiles, %d images, %s, %.1f s"),
		Map->columns, Map->rows, Tiles, Count, *Map->photo ? TEXT("a photo") : TEXT("no photo"), FPlatformTime::Seconds() - Started);
	Api.rs_heightmap_free(Map);
	return Root;
}

void ARobosimWorld::ShowStrips(const rs_world* W)
{
	if (FieldMaterials.IsEmpty()) return;
	rs_strip All[RS_STRIPS];
	uint64_t Version = 0;
	const int32 Count = FMath::Min<int32>(Api.rs_strips(W, All, RS_STRIPS, &Version), RS_STRIPS);
	if (Version == StripsSeen) return;
	StripsSeen = Version;
	if (!Strips)
	{
		Strips = UTexture2D::CreateTransient(RS_STRIPS, 2, PF_A32B32G32R32F);
		Strips->SRGB = false, Strips->Filter = TF_Nearest, Strips->NeverStream = true;
		Strips->UpdateResource();
	}
	FVector4f* Numbers = new FVector4f[RS_STRIPS * 2]();
	for (int32 I = 0; I < Count; ++I)
	{
		Numbers[I] = FVector4f(All[I].a[0], -All[I].a[1], All[I].b[0], -All[I].b[1]);
		Numbers[RS_STRIPS + I] = FVector4f(All[I].width / 2, All[I].makes, 0, 0);
	}
	Strips->UpdateTextureRegions(0, 1, new FUpdateTextureRegion2D(0, 0, 0, 0, RS_STRIPS, 2), RS_STRIPS * sizeof(FVector4f), sizeof(FVector4f), reinterpret_cast<uint8*>(Numbers),
		[](uint8* Data, const FUpdateTextureRegion2D* Regions) { delete[] reinterpret_cast<FVector4f*>(Data); delete Regions; });
	for (UMaterialInstanceDynamic* M : FieldMaterials)
	{
		M->SetTextureParameterValue(TEXT("Strips"), Strips);
		M->SetVectorParameterValue(TEXT("StripCount"), FLinearColor(Count, 0, 0, 0));
	}
}
