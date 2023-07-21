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
    void init( ProgressCallback processCallbackInput);

    void enterAgr();
    void createMesh();
    void findSeperateAreaOriginal();

    void findSeperateAreaOriginalEnd();
    void offsetFilterAreasEnd();
    void generateSupport(int cnt,int size);


    //void getContoursEnd();
    //void getCotrSupportEnd();
    //void getFillSupportEnd();

    void getBaseSupportEnd();
    void extendEnd();





    void finishGenerateSupportMesh();

    void finishSupportArg();



private:
    ProcessManager(){
        suffixStr = "Annotating...";
        processCallback = NULL;
    }


public:
    ProgressCallback processCallback;

private:
    QString suffixStr;
};

#endif // MODELMESHMANAGER_H
