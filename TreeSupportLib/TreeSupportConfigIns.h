#pragma once
#include "TreeSupportLibExport.h"
using namespace AnycubicSupport;
class TreeSupportConfigIns
{
private:
    TreeSupportConfigIns() {}
    static int getID();
public:
    static bool initConfig(const TreeSupportConfig &config);
    static const void* getChildConfig(int configId,const type_info& childTypeInfo);
    static bool initConfigGroup(const AnycubicSupport::SupportConfigGroup& configGroupIn,std::map<int,int>& oldToNewIDMap);
    static void clearConfig();

public:
    static TreeSupportConfigMy treeSupportConfig;
    static AnycubicSupport::SupportConfigGroup m_configGroup;
    static int ms_curConfigId;
    static int ms_configId;




};

