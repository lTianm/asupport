

#ifndef CUSTOMUTILS_H
#define CUSTOMUTILS_H
#include <chrono>
#include <iostream>
#include <QDebug>

extern  std::vector<double> pathVecv;
void start_timer();
std::vector<double>& pathVec();
void printPathVec();
void end_timer(const char *msg = nullptr);
void printRunPath(const char *msg);
#endif // CUSTOMUTILS_H
