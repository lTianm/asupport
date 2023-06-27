#include "ProcessManager.h"

ProcessManager &ProcessManager::instance()
{
    static ProcessManager mng;
    return mng;
}

[[ noreturn ]] void ProcessManager::throwErrorWithSave(std::string str)
{
    suffixStr = QString(str.c_str());
    finishByErr();
    throw str;
}
void ProcessManager::init( ProgressCallback processCallbackInput)
{
    processCallback = processCallbackInput;
}





void ProcessManager::finishByErr()
{
    if(processCallback)
        processCallback(100,-1 ,suffixStr);
}
void ProcessManager::enterAgr()
{
    if(processCallback)
        processCallback(2,0 ,suffixStr);
}
void ProcessManager::createMesh()
{
    if(processCallback)
        processCallback(5,0 ,suffixStr);
}
void ProcessManager::findSeperateAreaOriginalEnd()
{
    if(processCallback)
        processCallback(15,0 ,"findSeperateAreaOriginalEnd");
}
void ProcessManager::offsetFilterAreasEnd()
{
    if(processCallback)
        processCallback(25,0 ,"offsetFilterAreasEnd");
}
void ProcessManager::generateSupport(int cnt,int size)
{
    int pro = (int)(( (float)cnt/(float)size )*50);
    if(processCallback)
        processCallback(25+pro,0 ,"generateSupport");
}

/*
void ProcessManager::getContoursEnd()
{
    if(processCallback)
        processCallback(35,0 ,"getContoursEnd");
}
void ProcessManager::getCotrSupportEnd()
{
    if(processCallback)
        processCallback(50,0 ,"getCotrSupportEnd");
}
void ProcessManager::getFillSupportEnd()
{
    if(processCallback)
        processCallback(75,0 ,"getFillSupportEnd");
}
*/
void ProcessManager::getBaseSupportEnd()
{
    if(processCallback)
        processCallback(80,0 ,"getBaseSupportEnd");
}
void ProcessManager::extendEnd()
{
    if(processCallback)
        processCallback(92,0 ,"extendEnd");
}
void ProcessManager::finishGenerateSupportMesh()
{
    if(processCallback)
        processCallback(95,0 ,"finishGenerateSupportMesh");
}
void ProcessManager::finishSupportArg()
{
    if(processCallback)
        processCallback(100,0 ,"finishSupportArg");
}

