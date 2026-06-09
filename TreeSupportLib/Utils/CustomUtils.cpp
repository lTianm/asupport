

#include "Utils/CustomUtils.h"

//#include <windows.h> //这个头文件的引入位置有讲究，放错的顺序会头文件内部出现冲突
//#include <DbgHelp.h>
//#include <processthreadsapi.h>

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

 int end_timer(const char *msg)
{
	auto end_time_point = std::chrono::steady_clock::now();
    //std::cout << "[" << g_end_timer_time++ << "]: "<< std::endl;
    qDebug()<< "[" << g_end_timer_time++ << "]: ";
    //  std::chrono::milliseconds   microseconds
    int count = std::chrono::duration_cast<std::chrono::milliseconds>(end_time_point - g_start_time_point).count();
    qDebug() << count << " ms ";
    //std::cout << count << " ms "<< std::endl;
	if (msg)
    {
        qDebug() << "(" << msg << ") " ;//<< std::endl;
        //std::cout  << "(" << msg << ") "<< std::endl ;
    }
	g_start_time_point = end_time_point;
    return count;
}

int end_timer_release(const char *msg)
{
    auto end_time_point = std::chrono::steady_clock::now();
    std::cout << "[" << g_end_timer_time++ << "]: "<< std::endl;
    //  std::chrono::milliseconds   microseconds
    int count = std::chrono::duration_cast<std::chrono::milliseconds>(end_time_point - g_start_time_point).count();
    std::cout << count << " ms "<< std::endl;
    if (msg)
    {
        std::cout  << "(" << msg << ") "<< std::endl ;
    }
    g_start_time_point = end_time_point;
    return count;
}

void printRunPath(const char *msg)
{
    return ;
    std::cout <<msg <<std::endl;
}
// 判断一个浮点数是不是【无效值】（你遇到的那种）
bool isBadNumber(float x)
{
    // 1. NaN（不是数字）
    if (std::isnan(x)) return true;

    // 2. 无穷大
    if (std::isinf(x)) return true;

    // 3. 非规格化数 DEN（你看到的 #DEN）
    if (std::fpclassify(x) == FP_SUBNORMAL) return true;

    // 4. 绝对值过大（你看到的 e+29 这种野值）
    if (std::fabs(x) > 1e18) return true;

    // 5. 极端接近 0 的无效值
    if (std::fabs(x) < 1e-30 && x != 0.0f) return true;

    return false;
}
#ifdef _WIN32
void CompactProcessMemory(DWORD pid) {
    return; //关闭这个功能，因为有很多风险，且赤兔软件的调查结果应该没有使用这类技术。
    HANDLE hProcess = OpenProcess(PROCESS_SET_QUOTA | PROCESS_QUERY_INFORMATION, FALSE, pid);
    if (!hProcess) {
        //std::cerr << "OpenProcess failed: " << GetLastError() << std::endl;
        return;
    }

    // 紧缩工作集
    if (!SetProcessWorkingSetSizeEx(hProcess, (SIZE_T)-1, (SIZE_T)-1, QUOTA_LIMITS_HARDWS_MIN_ENABLE | QUOTA_LIMITS_HARDWS_MAX_DISABLE)) {
        //std::cerr << "SetProcessWorkingSetSizeEx failed: " << GetLastError() << std::endl;
    }
    // 清空未使用页
    if (!EmptyWorkingSet(hProcess)) {
        //std::cerr << "EmptyWorkingSet failed: " << GetLastError() << std::endl;
    }

    CloseHandle(hProcess);
}
#endif
/*
long  callBACk(_EXCEPTION_POINTERS* excp)
{


    //创建Dump文件
    //QTime::currentTime().toString("HH时mm分ss秒zzz.dmp").utf16()
    //QTime::currentTime().toString("HH时mm分ss秒zzz.dmp").utf16()
    HANDLE hDumpFile = CreateFile(L"zyl.dmp", GENERIC_WRITE, 0, NULL, CREATE_ALWAYS,FILE_ATTRIBUTE_NORMAL, NULL);
    // HANDLE hDumpFile=CreateFile(L"1.txt",GENERIC_WRITE,FILE_SHARE_READ,NULL,OPEN_EXISTING,FILE_ATTRIBUTE_NORMAL,NULL);
    if( hDumpFile != INVALID_HANDLE_VALUE){
        //Dump信息
        qDebug()<<"write dump";

        MINIDUMP_EXCEPTION_INFORMATION dumplnfo;
        dumplnfo.ExceptionPointers = excp;
        dumplnfo.ThreadId = GetCurrentThreadId();
        dumplnfo.ClientPointers = TRUE;
        //写入Dump文件内容
        bool res = MiniDumpWriteDump(GetCurrentProcess(), GetCurrentProcessId(), hDumpFile,MiniDumpNormal, &dumplnfo, NULL, NULL);
        if(res)
        {
            qDebug()<<"write dump suc";

        }
    }

    qDebug()<<"ong __stdcall callBACk(_EXCEPTION_POINTERS* ex";
    //QMessageBox::c(0,"Error","error",MB_OK);
    qDebug()<<"Error address "<<excp->ExceptionRecord->ExceptionAddress;
    qDebug()<< "eax %x ebx %x ecx %x edx %x/n"<<excp->ContextRecord->Rax<<excp->ContextRecord->Rbx<<excp->ContextRecord->Rcx<<excp->ContextRecord->Rdx;


    return EXCEPTION_EXECUTE_HANDLER;
}
void initDmp()
{
    SetUnhandledExceptionFilter(callBACk);

}
*/


