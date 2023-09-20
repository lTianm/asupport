#pragma once
#include "TreeSupportConfigIns.h"
TreeSupportConfigMy TreeSupportConfigIns::treeSupportConfig;

int TreeSupportConfigIns::ms_curConfigId = 0;
int TreeSupportConfigIns::ms_configId = -1;
 AnycubicSupport::SupportConfigGroup TreeSupportConfigIns::m_configGroup;

int TreeSupportConfigIns::getID()
{
    ms_configId++;
    return ms_configId;
}
void TreeSupportConfigIns::clearConfig()
{
    ms_curConfigId = -1;
    ms_configId = -1;
    m_configGroup.idToConfigMap.clear();
    m_configGroup.configsContainer.configVec.clear();
}

//不论时恢复场景，或者空场景下进行支撑生成，都需要设置当前config
bool  TreeSupportConfigIns::initConfig(const TreeSupportConfig &config)
{

    m_configGroup.configsContainer.configVec.push_back(config);

    //std::map<const type_info*,int> oneConfig;
    //oneConfig[&typeid(TreeSupportConfig)] = m_configGroup.configsContainer.configVec.size() -1;

    ms_curConfigId = getID();
    m_configGroup.idToConfigMap[ms_curConfigId] = m_configGroup.configsContainer.configVec.size() -1;

    return true;

}
bool TreeSupportConfigIns::updateConfig(const TreeSupportConfig &config)
{
    m_configGroup.configsContainer.configVec.push_back(config);
    ms_curConfigId = getID();
    m_configGroup.idToConfigMap[ms_curConfigId] = m_configGroup.configsContainer.configVec.size() -1;

    return true;
}
const TreeSupportConfig& TreeSupportConfigIns::getChildConfig(int configId)
{
    /*
    if(m_configGroup.idToConfigMap.find(configId) == m_configGroup.idToConfigMap.end())
    {
        return NULL;
    }
    int publishIndex = m_configGroup.idToConfigMap[configId][&childTypeInfo];
    if(childTypeInfo==typeid(TreeSupportConfig))
    {
        if(publishIndex >= m_configGroup.configsContainer.configVec.size())
            return NULL;
        return (void*)& m_configGroup.configsContainer.configVec[publishIndex];
    }
    */
    int publishIndex = m_configGroup.idToConfigMap[configId];
    return m_configGroup.configsContainer.configVec[publishIndex];

}
int TreeSupportConfigIns::getCurConfigId()
{
    return ms_curConfigId;
}
const TreeSupportConfig& TreeSupportConfigIns::getCurConfig()
{
    /*
    if(m_configGroup.idToConfigMap.find(configId) == m_configGroup.idToConfigMap.end())
    {
        return NULL;
    }
    int publishIndex = m_configGroup.idToConfigMap[configId][&childTypeInfo];
    if(childTypeInfo==typeid(TreeSupportConfig))
    {
        if(publishIndex >= m_configGroup.configsContainer.configVec.size())
            return NULL;
        return (void*)& m_configGroup.configsContainer.configVec[publishIndex];
    }
    */
    int publishIndex = m_configGroup.idToConfigMap[ms_curConfigId];
    return m_configGroup.configsContainer.configVec[publishIndex];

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
