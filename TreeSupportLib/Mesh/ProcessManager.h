#ifndef PROCESSMANAGER_H
#define PROCESSMANAGER_H



#include <unordered_map>
#include <list>
#include <chrono>
#include <QString>
#include "StructImpTreeSupportDef.h"
using namespace  TreeSupportDef;
class ProcessManager
{
public:
    static ProcessManager &instance();
    [[ noreturn ]] void throwErrorWithSave(std::string str);
    void finishByErr();

    inline void initSuffixStr()
    {
        suffixStr = "Annotating...";
    }
    void init( TreeSupportDef::ProgressCallback processCallbackInput);
    void init( TreeSupportDef::ProgressCallbackWithReturn processCallbackInput);
    void init( TreeSupportDef::ProgressCallback processCallbackInput,TreeSupportDef::ProgressCallbackWithReturn processCallbackWithReturnInput);

    bool enterAgr();
    bool createMesh();
    bool setModelIng();
    bool setModel(int progressValue);

    bool finishSetMode();
    bool finishSamplingPoint();
    bool finishSupportGenerate();
    bool finishMergeTree();
    bool connectTreeIng();
    bool finishConnectTree();
    bool finishBaseGenerate();
    bool argSucessEnd();
    bool generateSupport(int cnt,int size);
    void setStopFlag(bool stopFlag);
    void isNeedInterupWithSave();


    bool tipSearchIng();
    bool drawTreeIng();
    bool reinforceTreeIng();


    //void getContoursEnd();
    //void getCotrSupportEnd();
    //void getFillSupportEnd();

    bool extendEnd();





    bool finishSearchSupportArea();



public:
    ProcessManager(){
        suffixStr = "Annotating...";

        processCallbackWithReturn = nullptr;
        processCallback = nullptr;
        curProgValue = 1;
        isNeedStop = false;
    }
/*
private:
    ProcessManager(){
        suffixStr = "Annotating...";
        processCallback = NULL;
    }
*/

public:
    ProgressCallback processCallback;
    ProgressCallbackWithReturn processCallbackWithReturn;
    bool isNeedStop;
private:
    QString suffixStr;
    int curProgValue;
};

#endif // MODELMESHMANAGER_H
