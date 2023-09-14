#include <math.h>
using namespace std;

#include "Vector.h"
#include "matrix.h"

double CVector::tolerance = 1.0e-6;

CVector::CVector(int anrColumns)
{
    m_iColumn = anrColumns;
    values = new double[m_iColumn];

    for (int i = 0; i < m_iColumn; i++)
        values[i] = 0.0;
}

CVector::CVector(void)
{
    m_iColumn = 4;
    values = new double[m_iColumn];

    for (int i = 0; i < m_iColumn; i++)
        values[i] = 0.0;
}

CVector::CVector(const CVector &aVector)
{
    m_iColumn = aVector.m_iColumn;
    tolerance = aVector.tolerance;

    values = new double[m_iColumn];

    for (int j = 0; j < m_iColumn; j++)
        values[j] = aVector.values[j];
}

CVector::~CVector(void)
{
    if (values != NULL) delete[]values;
}

bool CVector::operator== (const CVector &aVector)
{
    if (m_iColumn != aVector.m_iColumn) return false;

    for (int j = 0; j < m_iColumn; j++)
        if (fabs(values[j] - aVector.values[j]) > tolerance) return false;

    return true;
}

CVector &CVector::operator= (const CVector &aVector)
{
    if (m_iColumn != aVector.m_iColumn)
    {
        if (values != NULL) delete[]values;

        m_iColumn = aVector.m_iColumn;
        values = new double[m_iColumn];
    }

    for (int j = 0; j < m_iColumn; j++)
        values[j] = aVector.values[j];
    return *this;
}

CVector &CVector::operator+= (const CVector &aVector)
{
    if (m_iColumn != aVector.m_iColumn) return (*this);

    for (int j = 0; j < m_iColumn; j++)
        values[j] += aVector.values[j];
    return (*this);
}

CVector &CVector::operator-= (const CVector &aVector)
{
    if (m_iColumn != aVector.m_iColumn) return (*this);

    for (int j = 0; j < m_iColumn; j++)
        values[j] -= aVector.values[j];
    return (*this);
}

CVector &CVector::operator*= (const double num)
{
    for (int j = 0; j < m_iColumn; j++)
        values[j] *= num;
    return (*this);
}

CVector &CVector::operator/= (const double num)
{
    if (fabs(num) < 0.00001) return (*this);
    for (int j = 0; j < m_iColumn; j++)
        values[j] /= num;
    return (*this);
}

CVector CVector::operator+ (const CVector &aVector) const
{
    CVector result(*this);
    if (m_iColumn != aVector.m_iColumn) return result;

    for (int j = 0; j < m_iColumn; j++)
        result.values[j] += aVector.values[j];
    return result;
}

CVector CVector::operator- (const CVector &aVector) const
{
    CVector result(*this);
    if (m_iColumn != aVector.m_iColumn) return result;

    for (int j = 0; j < m_iColumn; j++)
        result.values[j] -= aVector.values[j];
    return result;
}

double CVector::operator* (const CVector &aVector) const
{
    double result = 0.0;
    if (m_iColumn == aVector.m_iColumn)
    {
        for (int j = 0; j < m_iColumn; j++)
            result += values[j] * aVector.values[j];
    }
    return result;
}

CVector CVector::operator* (const CMatrix &aMatrix) const
{
    CVector result(aMatrix.m_iColumn);
    if (m_iColumn != aMatrix.m_iRow) return result;

    for (int i = 0; i < aMatrix.m_iColumn; i++)
        for (int j = 0; j < m_iColumn; j++)
            result[i] += values[j] * aMatrix(j, i);

    return result;
}

CVector CVector::operator* (const double num) const
{
    CVector result(*this);
    for (int j = 0; j < m_iColumn; j++)
        result.values[j] = values[j] * num;
    return result;
}

CVector CVector::operator/ (const double num) const
{
    CVector result(*this);
    if (fabs(num) < 0.00001) return result;

    for (int j = 0; j < m_iColumn; j++)
        result.values[j] = values[j] / num;
    return result;
}

double CVector::Max_Element(int &ic)
{
    double result = values[0];	ic = 0;
    for (int j = 0; j < m_iColumn; j++)
        if (result < values[j])
        {
            result = values[j];	ic = j;
        }

    return result;
}

double CVector::AbsMax_Element(int &ic)	// return column of the element
{
    double result = fabs(values[0]);	ic = 0;
    for (int j = 0; j < m_iColumn; j++)
        if (result < fabs(values[j]))
        {
            result = fabs(values[j]);	ic = j;
        }

    return result;
}

double CVector::Min_Element(int &ic)
{
    double result = values[0];	ic = 0;
    for (int j = 0; j < m_iColumn; j++)
        if (result > values[j])
        {
            result = values[j];	ic = j;
        }

    return result;
}

double CVector::AbsMin_Element(int &ic)
{
    double result = fabs(values[0]);	ic = 0;
    for (int j = 0; j < m_iColumn; j++)
        if (result > fabs(values[j]))
        {
            result = fabs(values[j]);	ic = j;
        }

    return result;
}

CVector CVector::cross3(const CVector &aVector)
{
    CVector result(aVector);
    if (m_iColumn == 3 && aVector.m_iColumn == 3)
    {
        result[0] = values[1] * aVector[2] - values[2] * aVector[1];
        result[1] = values[2] * aVector[0] - values[0] * aVector[2];
        result[2] = values[0] * aVector[1] - values[1] * aVector[0];
    }
    return result;
}

double CVector::dot3(const CVector &aVector)
{
    double result = 0.0;
    for (int j = 0; j < m_iColumn; j++)
        result += values[j] * aVector[j];
    return result;
}

CMatrix CVector::multiply3(const CVector &aVector)
{
    CMatrix result(m_iColumn, m_iColumn);
    for (int i = 0; i < m_iColumn; i++)
    {
        for (int j = 0; j < m_iColumn; j++)
            result(i, j) = values[i] * aVector[j];
    }
    return result;
}

double CVector::length() const
{
    double result = 0.0;
    for (int j = 0; j < m_iColumn; j++)
        result += values[j] * values[j];

    return sqrt(result);
}

double CVector::length2() const
{
    double result = 0.0;
    for (int j = 0; j < m_iColumn; j++)
        result += values[j] * values[j];

    return result;
}

void CVector::normalize()
{
    double dist = length();
    if (dist > 1e-6)
        *this /= dist;
}
