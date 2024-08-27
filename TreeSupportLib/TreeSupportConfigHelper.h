#pragma once
#include "TreeSupportLibExport.h"
#include <mutex>
using namespace AnycubicSupport;
class TreeSupportConfigHelper
{
private:
    TreeSupportConfigHelper() {}
    static int getID();


public:
    static bool initConfig(const TreeSupportConfigG &config);
    static bool updateConfig(const TreeSupportConfigG &config);
    static const TreeSupportConfigG& getChildConfig(int configId);
    static bool initConfigGroup(bool isNeedIdMap,const AnycubicSupport::SupportConfigGroup& configGroupIn,std::map<int,int>& oldToNewIDMap);
    static void clearConfig();
    static void resetId();
    static const TreeSupportConfigG& getCurConfig();
    static int getCurConfigId();
    static int getNodeAndTreeID();
    static int getNodeAndTreeTempID();
    static int getTipID();
    static int getRecordID();




public:
    static TreeSupportConfigMy treeSupportConfig;
    static AnycubicSupport::SupportConfigGroup m_configGroup;
    static int ms_curConfigId;
    static int ms_configId;
    static int ms_tipId;

    //因为客户端会在同一个场景下导入多个模型，需要对多个模型交替操作，做数据序列化时也可能一步操作序列化同一场景下的多个模型，所以ID 不能混淆，所以要用静态变量，但程序一直使用情况下，
    //比如切换场景后需要把之前的支撑数据清空，以免静态数据影响到下一次场景做支撑，所以需要提供清空场景中的静态数据，堆资源的接口
    static int ms_id;
    static int ms_recordId; //撤销重做使用的id
    static std::mutex configMutex;
    static std::mutex configContainMutex;




};

