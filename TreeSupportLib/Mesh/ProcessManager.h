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

    void enterAgr();
    void createMesh();
    void setModel(int progressValue);

    void finishSetMode();
    void finishSamplingPoint();
    void finishSupportGenerate();
    void finishMergeTree();
    void finishConnectTree();
    void finishBaseGenerate();
    void argSucessEnd();
    void generateSupport(int cnt,int size);


    //void getContoursEnd();
    //void getCotrSupportEnd();
    //void getFillSupportEnd();

    void extendEnd();





    void finishSearchSupportArea();



public:
    ProcessManager(){
        suffixStr = "Annotating...";
        processCallback = NULL;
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

private:
    QString suffixStr;
};

#endif // MODELMESHMANAGER_H
