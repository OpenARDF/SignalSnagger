#ifndef SIGNALSNAGGER_TEXT_UTILS_H_
#define SIGNALSNAGGER_TEXT_UTILS_H_

#include <stddef.h>

// Display queue rows include two position characters and up to ten LCD cells.
const char* clockNoticeRow(bool ready, unsigned row, bool rtcError = false);
bool only_digits(const char* text);
bool isDisplayable(const char* text, size_t maximumLength);

#endif /* SIGNALSNAGGER_TEXT_UTILS_H_ */
