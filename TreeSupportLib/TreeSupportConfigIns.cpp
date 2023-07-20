#pragma once
#include "TreeSupportConfigIns.h"
TreeSupportConfigMy TreeSupportConfigIns::treeSupportConfig;

int TreeSupportConfigIns::ms_curConfigId = 0;
int TreeSupportConfigIns::ms_configId = 0;
 AnycubicSupport::SupportConfigGroup TreeSupportConfigIns::m_configGroup;

int TreeSupportConfigIns::getID()
{
    ms_configId++;
    return ms_configId;
}
void TreeSupportConfigIns::clearConfig()
{
    ms_curConfigId = 0;
    ms_configId = 0;
    m_configGroup.idToConfigMap.clear();
    m_configGroup.configsContainer.breakPointConfigVec.clear();
    m_configGroup.configsContainer.connectTopConfigVec.clear();
    m_configGroup.configsContainer.ConnectBottomConfigVec.clear();
    m_configGroup.configsContainer.ConnectPlatformConfigVec.clear();
    m_configGroup.configsContainer.BrunchConfigVec.clear();
    m_configGroup.configsContainer.TrunkConfigVec.clear();
    m_configGroup.configsContainer.CrossConnectionConfigVec.clear();
    m_configGroup.configsContainer.BarFilterConfigVec.clear();
    m_configGroup.configsContainer.SupportParaBarConfigVec.clear();

}

//不论时恢复场景，或者空场景下进行支撑生成，都需要设置当前config
bool  TreeSupportConfigIns::initConfig(const TreeSupportConfig &config)
{

    m_configGroup.configsContainer.TrunkConfigVec.push_back(config.trunk);
    m_configGroup.configsContainer.BrunchConfigVec.push_back(config.brunch);
    m_configGroup.configsContainer.BarFilterConfigVec.push_back(config.barFilter);
    m_configGroup.configsContainer.breakPointConfigVec.push_back(config.breakPoint);
    m_configGroup.configsContainer.connectTopConfigVec.push_back(config.connectTop);
    m_configGroup.configsContainer.ConnectBottomConfigVec.push_back(config.connectBottom);
    m_configGroup.configsContainer.SupportParaBarConfigVec.push_back(config.supportParaBar);
    m_configGroup.configsContainer.ConnectPlatformConfigVec.push_back(config.connectPlatform);
    m_configGroup.configsContainer.CrossConnectionConfigVec.push_back(config.crossConnection);
    std::map<const type_info*,int> oneConfig;
    oneConfig[&typeid(config.trunk)] = m_configGroup.configsContainer.TrunkConfigVec.size() -1;
    oneConfig[&typeid(config.brunch)] = m_configGroup.configsContainer.BrunchConfigVec.size() -1;
    oneConfig[&typeid(config.barFilter)] = m_configGroup.configsContainer.BarFilterConfigVec.size() -1;
    oneConfig[&typeid(config.breakPoint)] = m_configGroup.configsContainer.breakPointConfigVec.size() -1;
    oneConfig[&typeid(config.connectTop)] = m_configGroup.configsContainer.connectTopConfigVec.size() -1;
    oneConfig[&typeid(config.connectBottom)] = m_configGroup.configsContainer.ConnectBottomConfigVec.size() -1;
    oneConfig[&typeid(config.supportParaBar)] = m_configGroup.configsContainer.SupportParaBarConfigVec.size() -1;
    oneConfig[&typeid(config.connectPlatform)] = m_configGroup.configsContainer.ConnectPlatformConfigVec.size() -1;
    oneConfig[&typeid(config.crossConnection)] = m_configGroup.configsContainer.CrossConnectionConfigVec.size() -1;
    ms_curConfigId = getID();
    m_configGroup.idToConfigMap[ms_curConfigId] = std::move(oneConfig);

/* test
    TreeSupportConfig::Trunk* childConfig = (TreeSupportConfig::Trunk*)(getChildConfig(m_curConfigId,typeid(TreeSupportConfig::Trunk)));
    float botWidth = childConfig->botWidth;
    float topWidth = childConfig->topWidth;
    float maxHeight = childConfig->maxHeight;
    */
    return true;

}
const void* TreeSupportConfigIns::getChildConfig(int configId,const type_info& childTypeInfo)
{
    if(m_configGroup.idToConfigMap.find(configId) == m_configGroup.idToConfigMap.end())
    {
        return NULL;
    }
    int publishIndex = m_configGroup.idToConfigMap[configId][&childTypeInfo];
    if(childTypeInfo==typeid(TreeSupportConfig::BreakPoint))
    {
        if(publishIndex >= m_configGroup.configsContainer.breakPointConfigVec.size())
            return NULL;
        return (void*)& m_configGroup.configsContainer.breakPointConfigVec[publishIndex];
    }
    else if(childTypeInfo==typeid(TreeSupportConfig::ConnectTop))
    {
        if(publishIndex >= m_configGroup.configsContainer.connectTopConfigVec.size())
            return NULL;
        return (void*)& m_configGroup.configsContainer.connectTopConfigVec[publishIndex];
    }
    else if(childTypeInfo==typeid(TreeSupportConfig::ConnectBottom))
    {
        if(publishIndex >= m_configGroup.configsContainer.ConnectBottomConfigVec.size())
            return NULL;
        return (void*)& m_configGroup.configsContainer.ConnectBottomConfigVec[publishIndex];
    }
    else if(childTypeInfo==typeid(TreeSupportConfig::ConnectPlatform))
    {
        if(publishIndex >= m_configGroup.configsContainer.ConnectPlatformConfigVec.size())
            return NULL;
        return (void*)& m_configGroup.configsContainer.ConnectPlatformConfigVec[publishIndex];
    }
    else if(childTypeInfo==typeid(TreeSupportConfig::Brunch))
    {
        if(publishIndex >= m_configGroup.configsContainer.BrunchConfigVec.size())
            return NULL;
        return (void*)& m_configGroup.configsContainer.BrunchConfigVec[publishIndex];
    }
    else if(childTypeInfo==typeid(TreeSupportConfig::Trunk))
    {
        if(publishIndex >= m_configGroup.configsContainer.TrunkConfigVec.size())
            return NULL;
        return (void*)& m_configGroup.configsContainer.TrunkConfigVec[publishIndex];
    }
    else if(childTypeInfo==typeid(TreeSupportConfig::CrossConnection))
    {
        if(publishIndex >= m_configGroup.configsContainer.CrossConnectionConfigVec.size())
            return NULL;
        return (void*)& m_configGroup.configsContainer.CrossConnectionConfigVec[publishIndex];
    }
    else if(childTypeInfo==typeid(TreeSupportConfig::BarFilter))
    {
        if(publishIndex >= m_configGroup.configsContainer.BarFilterConfigVec.size())
            return NULL;
        return (void*)& m_configGroup.configsContainer.BarFilterConfigVec[publishIndex];
    }
    else if(childTypeInfo==typeid(TreeSupportConfig::SupportParaBar))
    {
        if(publishIndex >= m_configGroup.configsContainer.SupportParaBarConfigVec.size())
            return NULL;
        return (void*)& m_configGroup.configsContainer.SupportParaBarConfigVec[publishIndex];
    }
    return NULL;

}
//用做场景恢复，恢复时暂时认为会先把原先的数据清空
bool TreeSupportConfigIns::initConfigGroup(const AnycubicSupport::SupportConfigGroup& configGroupIn,std::map<int,int>& oldToNewConfigIDMap)
{

    clearConfig();

    m_configGroup.configsContainer = configGroupIn.configsContainer;
    int newId = 0;
    for(auto& ele:configGroupIn.idToConfigMap)
    {
        newId = getID();
        m_configGroup.idToConfigMap[newId] = ele.second;  //使用自己内部的计数器ID
        oldToNewConfigIDMap[ele.first] = newId;

    }

    return true;
}
