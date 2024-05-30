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
void ProcessManager::init( TreeSupportDef::ProgressCallback processCallbackInput)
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
void ProcessManager::setModel(int progressValue) //3 到 15的值
{
    if(processCallback)
        processCallback(progressValue,0 ,suffixStr);
}
void ProcessManager::createMesh()
{
    if(processCallback)
        processCallback(5,0 ,suffixStr);
}
void ProcessManager::finishSetMode()
{
    if(processCallback)
        processCallback(15,0 ,"finishSetMode");
}
void ProcessManager::finishSearchSupportArea()
{
    if(processCallback)
        processCallback(25,0 ,"finishSearchSupportArea");
}
void ProcessManager::finishSamplingPoint()
{
    if(processCallback)
        processCallback(35,0 ,"finishSamplingPoint");
}
void ProcessManager::generateSupport(int cnt,int size)
{
    int pro = (int)(( (float)cnt/(float)size )*50);
    if(processCallback)
        processCallback(25+pro,0 ,"generateSupport");
}


void ProcessManager::finishSupportGenerate()
{
    if(processCallback)
        processCallback(60,0 ,"finishSupportGenerate");
}
void ProcessManager::finishMergeTree()
{
    if(processCallback)
        processCallback(70,0 ,"finishMergeTree");
}
void ProcessManager::finishConnectTree()
{
    if(processCallback)
        processCallback(80,0 ,"finishConnectTree");
}

void ProcessManager::finishBaseGenerate()
{
    if(processCallback)
        processCallback(90,0 ,"finishBaseGenerate");
}
void ProcessManager::argSucessEnd()
{
    if(processCallback)
        processCallback(100,0 ,"argSucessEnd");
}


