
#include "Utils/CustomUtils.h"
#include <chrono>
#include <iostream>
#include <QDebug>

std::chrono::time_point<std::chrono::steady_clock> g_start_time_point;
size_t g_end_timer_time = 0;
std::vector<double> pathVecv;

std::vector<double>& pathVec()
{
    return pathVecv;
}
void printPathVec()
{
    for(int i=0;i < pathVec().size();i++)
    {
        //qDebug()<<"zyl "<<pathVec[i];
        qDebug("zyl %lf",pathVec()[i]);
    }
}

 void start_timer()
{
	g_start_time_point = std::chrono::steady_clock::now();
	g_end_timer_time = 0;
}

 void end_timer(const char *msg)
{
	auto end_time_point = std::chrono::steady_clock::now();
    //std::cout << "[" << g_end_timer_time++ << "]: ";
    qDebug()<< "[" << g_end_timer_time++ << "]: ";
    qDebug() << std::chrono::duration_cast<std::chrono::milliseconds>(end_time_point - g_start_time_point).count() << " ms ";
	if (msg)
        qDebug() << "(" << msg << ") " ;//<< std::endl;
	g_start_time_point = end_time_point;
}

void printRunPath(const char *msg)
{
    return ;
    std::cout <<msg <<std::endl;
}

