#pragma once
#include "TreeSupportConfigHelper.h"
#include "Utils/CustomUtils.h"
#include <iostream>

TreeSupportConfigMy TreeSupportConfigHelper::treeSupportConfig;
TreeSupportConfigGlobal TreeSupportConfigHelper::treeSupportGlobalConfig;

int TreeSupportConfigHelper::ms_curConfigId = -1; // -1; //只要有参数设置进支撑库，这个数值一定会更新到 》=0  以上的数值
int TreeSupportConfigHelper::ms_configId = -1;
int  TreeSupportConfigHelper::ms_id = 0;
int TreeSupportConfigHelper::ms_tipId = -1;
int TreeSupportConfigHelper::ms_recordId = 0;
std::mutex TreeSupportConfigHelper::configMutex;
std::mutex TreeSupportConfigHelper::configContainMutex;

AnycubicSupport::SupportConfigGroup TreeSupportConfigHelper::m_configGroup;

/*
#define MY_ASSERT(condition) \
assert(condition); \
if(!(condition) )\
{\
    int* a = new int;\
    a = nullptr;\
    *a = 1;\
} \
*/



int TreeSupportConfigHelper::getID()
{
    std::lock_guard<std::mutex> locker(configMutex);
    ms_configId++;
    return ms_configId;
}

int TreeSupportConfigHelper::getNodeAndTreeID()
{
    std::lock_guard<std::mutex> locker(configMutex);
    ms_tipId++;
    return ms_tipId;
}
int TreeSupportConfigHelper::getTipID()
{
    std::lock_guard<std::mutex> locker(configMutex);
    ms_tipId++;
    return ms_tipId;
}
int TreeSupportConfigHelper::getNodeAndTreeTempID() //考虑到客户端渲染时把预览和非预览放到一块进行渲染显示，客户端要求不同的id值，所以与非预览采用同一个计数器
{
    //return 1;
    std::lock_guard<std::mutex> locker(configMutex);
    ms_tipId++;
    return ms_tipId;
}
int TreeSupportConfigHelper::getRecordID()
{
    std::lock_guard<std::mutex> locker(configMutex);
    ms_recordId++;
    if(ms_recordId < 0)
        ms_recordId = ms_recordId;
    return ms_recordId;
}
void TreeSupportConfigHelper::clearConfig()
{
    ms_id = 0;
    ms_curConfigId = -1;
    ms_configId = -1;
    ms_tipId = -1;
    ms_recordId = 0;
    m_configGroup.idToConfigMap.clear();
    m_configGroup.configsContainer.configVec.clear();
}

void TreeSupportConfigHelper::resetId(){
    ms_id = 0;
    ms_curConfigId = -1;
    ms_configId = -1;
    ms_tipId = -1;
    ms_recordId = 0;
}
bool TreeSupportConfigHelper::isConfigValueChange(const TreeSupportConfigG &config)
{
    if(m_configGroup.configsContainer.configVec.size() ==0)
        return true;
    const TreeSupportConfigG& curConfig = getCurConfig();
    int res = memcmp(&config,&curConfig,sizeof(TreeSupportConfigG));
    if(res==0)
        return false;
    return true;

}
//不论时恢复场景，或者空场景下进行支撑生成，都需要设置当前config
bool  TreeSupportConfigHelper::initConfig(const TreeSupportConfigG &config)
{
    std::lock_guard<std::mutex> containLocker(configContainMutex);
    m_configGroup.configsContainer.configVec.push_back(config);

    //std::map<const type_info*,int> oneConfig;
    //oneConfig[&typeid(TreeSupportConfig)] = m_configGroup.configsContainer.configVec.size() -1;

    ms_curConfigId = getID();
    m_configGroup.idToConfigMap[ms_curConfigId] = m_configGroup.configsContainer.configVec.size() -1;

    return true;

}
bool TreeSupportConfigHelper::updateConfig(const TreeSupportConfigG &config)
{
    std::lock_guard<std::mutex> containLocker(configContainMutex);
    m_configGroup.configsContainer.configVec.push_back(config);
    ms_curConfigId = getID();
    m_configGroup.idToConfigMap[ms_curConfigId] = m_configGroup.configsContainer.configVec.size() -1;

    return true;
}
int TreeSupportConfigHelper::addConfig(const TreeSupportConfigG &config)
{
    std::lock_guard<std::mutex> containLocker(configContainMutex);
    m_configGroup.configsContainer.configVec.push_back(config);
    int tempId = getID();
    m_configGroup.idToConfigMap[tempId] = m_configGroup.configsContainer.configVec.size() -1;

    return tempId;
}
const TreeSupportConfigG& TreeSupportConfigHelper::getChildConfig(int configId)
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
#ifdef DUMP_CONFIG_CHECK
    //MY_ASSERT(false);
    MY_ASSERT(configId>=0);
    MY_ASSERT( m_configGroup.idToConfigMap.find(configId)!= m_configGroup.idToConfigMap.end() );
#endif
    int publishIndex = m_configGroup.idToConfigMap[configId];
#ifdef DUMP_CONFIG_CHECK
    MY_ASSERT(publishIndex<m_configGroup.configsContainer.configVec.size());
    MY_ASSERT(publishIndex >=0);
#endif
    return m_configGroup.configsContainer.configVec[publishIndex];

}
int TreeSupportConfigHelper::getCurConfigId()
{
    return ms_curConfigId;
}
const TreeSupportConfigG& TreeSupportConfigHelper::getCurConfig()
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

    int publishIndex = -1;
    if(ms_curConfigId < 0) //提升健壮性加入的代码,不能修改成员数值，否则容易引起其他逻辑错误  //ms_curConfigId 取值为 -1 时的处理
    {
        if(m_configGroup.idToConfigMap.size() >0)
        {
            int curConfigIdTemp  = m_configGroup.idToConfigMap.begin()->first;
            publishIndex = m_configGroup.idToConfigMap[curConfigIdTemp];
        }
        else
        {

            if(m_configGroup.configsContainer.configVec.size()>0)
            {
                publishIndex = 0;
            }
            else
            {
                //这种情况异常崩溃也可以
                MY_ASSERT(false);
            }
        }
    }
    else
    {
        publishIndex = m_configGroup.idToConfigMap[ms_curConfigId];
    }
    return m_configGroup.configsContainer.configVec[publishIndex];

}
//用做场景恢复，恢复时暂时认为会先把原先的数据清空
bool TreeSupportConfigHelper::initConfigGroup(bool isNeedIdMap,const AnycubicSupport::SupportConfigGroup& configGroupIn,std::map<int,int>& oldToNewConfigIDMap)
{

   // clearConfig();// 在 TreeSupportLib 中的构造函数中已经 清空过，并且程序中只清空一次。
    std::lock_guard<std::mutex> containLocker(configContainMutex);
    //m_configGroup.configsContainer = configGroupIn.configsContainer;
    int newId = 0;
    for(auto& ele:configGroupIn.idToConfigMap)
    {
        if(isNeedIdMap)
            newId = getID();
        else
            newId = ele.first;
        m_configGroup.configsContainer.configVec.push_back(configGroupIn.configsContainer.configVec[ele.second]);
        m_configGroup.idToConfigMap[newId] = m_configGroup.configsContainer.configVec.size()-1;  //使用自己内部的计数器ID
        oldToNewConfigIDMap[ele.first] = newId;

    }

    return true;
}
