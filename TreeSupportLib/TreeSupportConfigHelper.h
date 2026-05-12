#pragma once
#include "TreeSupportLibExport.h"
#include <mutex>
using namespace AnycubicSupport;
class TreeSupportConfigHelper
{
private:
    TreeSupportConfigHelper() {

    }
    static int getID();

//所有支撑对象创建时，sharedPtr备份一份到支撑库中的池中，保存场景时检查这个池子中的支撑对象的shaerdPtr中的计数器，计数器为1 时则说明只有
    //当前这个池子再使用，客户端已经不再使用，这时可以释放这个sharedptr
    //备份场景时检查所有支撑对象依赖的configId,统计出最小值最大值，不在这个区域的configid 对应的config对象进行删除，这样可以防止软件长期
    //不关产生的不用的config占据内存。
    //同时导出场景时每个支撑对象导出场景中的config对象只导出它用到的confgi，不要全部导出
public:
    static bool initConfig(const TreeSupportConfigG &config);
    static bool updateConfig(const TreeSupportConfigG &config);
    static int addConfig(const TreeSupportConfigG &config);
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
    static bool isConfigValueChange(const TreeSupportConfigG &config);



public:
    static TreeSupportConfigMy treeSupportConfig;
    static TreeSupportConfigGlobal treeSupportGlobalConfig;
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

