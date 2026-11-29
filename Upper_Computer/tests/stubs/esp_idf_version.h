#pragma once
#define ESP_IDF_VERSION_VAL(a, b, c) (((a) << 16) | ((b) << 8) | (c))
#ifndef STUB_IDF
#define STUB_IDF ESP_IDF_VERSION_VAL(5, 5, 0)
#endif
#define ESP_IDF_VERSION STUB_IDF
