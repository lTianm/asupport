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
void ProcessManager::init( TreeSupportDef::ProgressCallbackWithReturn processCallbackInput)
{
    processCallbackWithReturn = processCallbackInput;
}
void ProcessManager::init( TreeSupportDef::ProgressCallback processCallbackInput,TreeSupportDef::ProgressCallbackWithReturn processCallbackWithReturnInput)
{
     processCallback = processCallbackInput;
    processCallbackWithReturn = processCallbackWithReturnInput;
}





void ProcessManager::finishByErr()
{

    if(processCallback)
        processCallback(100,-1 ,suffixStr);
    else if(processCallbackWithReturn)
    {
        processCallbackWithReturn(100,-1 ,suffixStr); //true为点击了取消按钮
    }
    std::cout<<"zyl finishByErr<<100"<<std::endl;
}
bool ProcessManager::enterAgr()
{
    curProgValue = 2;
    if(processCallback)
        processCallback(2,0 ,suffixStr);
    else if(processCallbackWithReturn)
    {
       return processCallbackWithReturn(2,0 ,suffixStr); //true为点击了取消按钮
    }
    return false;//没有点击取消按钮
}
bool ProcessManager::setModelIng()
{
    if(processCallback)
        processCallback(curProgValue,0 ,suffixStr);
    else if(processCallbackWithReturn)
    {
        bool res = processCallbackWithReturn(curProgValue,0 ,suffixStr); //true为点击了取消按钮
        if(res)
        {
            res = res;
        }
        return res;
    }
    return false;//没有点击取消按钮
}
bool ProcessManager::setModel(int progressValue) //3 到 15的值
{
    curProgValue = progressValue;
    if(processCallback)
        processCallback(progressValue,0 ,suffixStr);
    else if(processCallbackWithReturn)
    {
        return processCallbackWithReturn(progressValue,0 ,suffixStr); //true为点击了取消按钮
    }
    return false;//没有点击取消按钮
}
bool ProcessManager::createMesh()
{
    curProgValue = 5;
    if(processCallback)
        processCallback(5,0 ,suffixStr);
    else if(processCallbackWithReturn)
    {
        return processCallbackWithReturn(5,0 ,suffixStr); //true为点击了取消按钮
    }
    return false;//没有点击取消按钮
}
bool ProcessManager::finishSetMode()
{
    curProgValue = 15;
    if(processCallback)
        processCallback(15,0 ,"finishSetMode");
    else if(processCallbackWithReturn)
    {
        return processCallbackWithReturn(15,0 ,"finishSetMode"); //true为点击了取消按钮
    }
    return false;//没有点击取消按钮
}
bool ProcessManager::finishSearchSupportArea()
{
    curProgValue = 25;
    if(processCallback)
        processCallback(25,0 ,"finishSearchSupportArea");
    else if(processCallbackWithReturn)
    {
        return processCallbackWithReturn(25,0 ,"finishSearchSupportArea"); //true为点击了取消按钮
    }
    return false;//没有点击取消按钮
}
bool ProcessManager::finishSamplingPoint()
{
    curProgValue = 35;
    if(processCallback)
        processCallback(35,0 ,"finishSamplingPoint");
    else if(processCallbackWithReturn)
    {
        return processCallbackWithReturn(35,0 ,"finishSamplingPoint"); //true为点击了取消按钮
    }
    return false;//没有点击取消按钮
}
bool ProcessManager::generateSupport(int cnt,int size)
{
    int pro = (int)(( (float)cnt/(float)size )*50);
    curProgValue = 25+pro;
    if(processCallback)
        processCallback(25+pro,0 ,"generateSupport");
    else if(processCallbackWithReturn)
    {
        return processCallbackWithReturn(25+pro,0 ,"generateSupport"); //true为点击了取消按钮
    }
    return false;//没有点击取消按钮
}


bool ProcessManager::finishSupportGenerate()
{
    curProgValue = 60;
    if(processCallback)
        processCallback(60,0 ,"finishSupportGenerate");
    else if(processCallbackWithReturn)
    {
        return processCallbackWithReturn(60,0 ,"finishSupportGenerate"); //true为点击了取消按钮
    }
    return false;//没有点击取消按钮
}
bool ProcessManager::finishMergeTree()
{
    curProgValue = 70;
    if(processCallback)
        processCallback(70,0 ,"finishMergeTree");
    else if(processCallbackWithReturn)
    {
        return processCallbackWithReturn(70,0 ,"finishMergeTree"); //true为点击了取消按钮
    }
    return false;//没有点击取消按钮
}
bool ProcessManager::connectTreeIng()
{
    if(processCallback)
        processCallback(curProgValue,0 ,"connectTreeIng");
    else if(processCallbackWithReturn)
    {
        return processCallbackWithReturn(curProgValue,0 ,"connectTreeIng"); //true为点击了取消按钮
    }
    return false;//没有点击取消按钮
}
bool ProcessManager::finishConnectTree()
{
    curProgValue = 80;
    if(processCallback)
        processCallback(80,0 ,"finishConnectTree");
    else if(processCallbackWithReturn)
    {
        return processCallbackWithReturn(80,0 ,"finishConnectTree"); //true为点击了取消按钮
    }
    return false;//没有点击取消按钮
}

bool ProcessManager::finishBaseGenerate()
{
    curProgValue = 90;
    if(processCallback)
        processCallback(90,0 ,"finishBaseGenerate");
    else if(processCallbackWithReturn)
    {
        return processCallbackWithReturn(90,0 ,"finishBaseGenerate"); //true为点击了取消按钮
    }
    return false;//没有点击取消按钮
}
bool ProcessManager::argSucessEnd()
{
    if(processCallback)
        processCallback(100,0 ,"argSucessEnd");
    else if(processCallbackWithReturn)
    {
        return processCallbackWithReturn(100,0 ,"argSucessEnd"); //true为点击了取消按钮
    }
    return false;//没有点击取消按钮
}
void ProcessManager::setStopFlag(bool stopFlag)
{
    isNeedStop = stopFlag;
}
void ProcessManager::isNeedInterupWithSave()
{
    if(isNeedStop)
    {
        isNeedStop = false;
        throwErrorWithSave("interup");
    }
}


bool ProcessManager::tipSearchIng()
{
    //curProgValue = 25;
    if(processCallback)
        processCallback(curProgValue,0 ,"tipSearchIng");
    else if(processCallbackWithReturn)
    {
        return processCallbackWithReturn(curProgValue,0 ,"tipSearchIng"); //true为点击了取消按钮
    }
    return false;//没有点击取消按钮
}

bool ProcessManager::drawTreeIng()
{
    //curProgValue = 25;
    if(processCallback)
        processCallback(curProgValue,0 ,"drawTreeIng");
    else if(processCallbackWithReturn)
    {
        return processCallbackWithReturn(curProgValue,0 ,"drawTreeIng"); //true为点击了取消按钮
    }
    return false;//没有点击取消按钮
}
bool ProcessManager::reinforceTreeIng()
{
    //curProgValue = 25;
    if(processCallback)
        processCallback(curProgValue,0 ,"reinforceTreeIng");
    else if(processCallbackWithReturn)
    {
        return processCallbackWithReturn(curProgValue,0 ,"reinforceTreeIng"); //true为点击了取消按钮
    }
    return false;//没有点击取消按钮
}
