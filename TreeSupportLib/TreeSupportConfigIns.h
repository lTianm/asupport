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
    static bool updateConfig(const TreeSupportConfig &config);
    static const TreeSupportConfig& getChildConfig(int configId);
    static bool initConfigGroup(const AnycubicSupport::SupportConfigGroup& configGroupIn,std::map<int,int>& oldToNewIDMap);
    static void clearConfig();
    static const TreeSupportConfig& getCurConfig();
    static int getCurConfigId();


public:
    static TreeSupportConfigMy treeSupportConfig;
    static AnycubicSupport::SupportConfigGroup m_configGroup;
    static int ms_curConfigId;
    static int ms_configId;




};

