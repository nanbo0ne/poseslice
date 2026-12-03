#pragma once
#include "CoreMinimal.h"

int CurrentAnatomyLanguage();
const TCHAR* AnatomyLanguageName(int index);
void InitAnatomyLanguage();
void SetAnatomyLanguage(int index,bool persist);
FString Tr(const FString& source);
inline FText LocalText(const FString& source) { return FText::FromString(Tr(source)); }
