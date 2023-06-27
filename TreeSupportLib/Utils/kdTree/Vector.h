#pragma once

//#include "header.h"

class CMatrix;
class  CVector
//class  CVector
{
	friend class CMatrix;
public:
	static double tolerance; 
protected:
	int m_iColumn;
	double *values; 

public:
	CVector(int anrColumns);
    CVector(void);
    CVector(const CVector &aVector);
    ~CVector(void);

    int NrColumns(void) const { return m_iColumn; }
	double &  operator [](int i) 	{ return (values[i]); }
	const double & operator [](int i) const	{ return (values[i]); }

	bool operator== (const CVector &aVector);
   CVector &operator= (const CVector &aVector);

	CVector &operator += (const CVector &aVector);
    CVector &operator -= (const CVector &aVector);
    CVector &operator *= (const double num);
    CVector &operator /= (const double num);

     CVector operator+ (const CVector &aVector) const;
    CVector operator- (const CVector &aVector) const;
    double operator* (const CVector &aVector) const; // point multiply
    CVector operator* (const double num) const;
    CVector operator* (const CMatrix &aMatrix) const;
    CVector operator/ (const double num) const;

	double Max_Element(int &ic);
	double Min_Element(int &ic);
	double AbsMax_Element(int &ic);
	double AbsMin_Element(int &ic);

	CVector cross3(const CVector &aVector);
	double dot3(const CVector &aVector);
	CMatrix multiply3(const CVector &aVector);

	double	length() const;
	double	length2() const;
	void	normalize();
};
