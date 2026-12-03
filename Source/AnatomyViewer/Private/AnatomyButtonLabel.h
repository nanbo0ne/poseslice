#pragma once

#include "Widgets/Layout/SScaleBox.h"
#include "Widgets/Text/STextBlock.h"

// The button allocates its original padded slot. Only the single-line label scales.
inline TSharedRef<SWidget> FitButtonLabel(TSharedRef<STextBlock> Label,
    EHorizontalAlignment Alignment = HAlign_Center)
{
    return SNew(SScaleBox)
        .Stretch(EStretch::ScaleToFit)
        .StretchDirection(EStretchDirection::DownOnly)
        .HAlign(Alignment)
        .VAlign(VAlign_Center)
        [ Label ];
}
