

#ifndef CUSTOMUTILS_H
#define CUSTOMUTILS_H

/*
#include <windows.h> //这个头文件的引入位置有讲究，放错的顺序会头文件内部出现冲突
#include <DbgHelp.h>
#include <processthreadsapi.h>
*/
#include <chrono>
#include <iostream>
#include <QDebug>

extern  std::vector<double> pathVecv;
void start_timer();
std::vector<double>& pathVec();
void printPathVec();
void end_timer(const char *msg = nullptr);
void printRunPath(const char *msg);

//long __stdcall callBACk(_EXCEPTION_POINTERS* excp);
//void initDmp();


#endif // CUSTOMUTILS_H
