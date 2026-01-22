#include <windows.h>
#include <psapi.h>
#include <iostream>

#ifndef CUSTOMUTILS_H
#define CUSTOMUTILS_H

//




//
#include <chrono>
#include <iostream>
#include <QDebug>

using namespace std;

extern  std::vector<double> pathVecv;


#define MY_ASSERT(condition) \
assert(condition); \
    if(!(condition) )\
{\
        int* a = new int;\
        a = nullptr;\
        *a = 1;\
} \


void start_timer();
std::vector<double>& pathVec();
void printPathVec();
int end_timer(const char *msg = nullptr);
void printRunPath(const char *msg);
#pragma comment(lib, "psapi.lib")
void CompactProcessMemory(DWORD pid);

//__stdcall
/*
long  __stdcall callBACk(_EXCEPTION_POINTERS* excp);
void initDmp();
*/

#endif // CUSTOMUTILS_H
