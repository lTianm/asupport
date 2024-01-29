#pragma once


class CVector;
//class DLPDLL_API CMatrix
class  CMatrix
{
	friend class CVector;

public:
	static double tolerance;
protected:
	int m_iColumn, m_iRow;
	double *values;
public:
    CMatrix(void);
	CMatrix(int aNrRows, int aNrColumns);
    CMatrix(const CMatrix &aMatrix);
    ~CMatrix(void);
    void LoadIdentity(void);
	void LoadZero(void);

    int getRows(void) const { return m_iRow; }
    int getColumns(void) const { return m_iColumn; }
	double &operator()(int aRow,int aColumn) 	{ return (values[aRow*m_iColumn+aColumn]); }
	const double &operator()(int aRow,int aColumn) const	{ return (values[aRow*m_iColumn+aColumn]); }

	double Max_Element(int &ir, int &ic);
	double Min_Element(int &ir, int &ic);
	double AbsMax_Element(int &ir, int &ic);
	double AbsMin_Element(int &ir, int &ic);
   
	CVector getRow(int RowNum) const;
    CVector getColumn(int ColumnNum) const;

	void setRow(int RowNum, const CVector &aRow);
    void setColumn(int ColumnNum, const CVector &aCol);

	CMatrix &operator= (const CMatrix &aMatrix);
    CMatrix &operator+= (const CMatrix &aMatrix);
    CMatrix &operator-= (const CMatrix &aMatrix);
    CMatrix &operator*= (const double num);
    CMatrix &operator/= (const double num);
    CMatrix operator+ (const CMatrix &aMatrix) const;
    CMatrix operator- (const CMatrix &aMatrix) const;
    CMatrix operator* (const double num) const;
    CMatrix operator/ (const double num) const;
    CMatrix operator* (const CMatrix &aMatrix) const;
    CVector operator* (const CVector &aVector) const;
	
	CMatrix Trans(void) const;
	CMatrix Inverse(void) const;
	double Det(void) const;
protected:
	CMatrix Adjoint2x2(void) const;
	CMatrix Adjoint3x3(void) const;
	CMatrix Adjoint4x4(void) const;

	double det2x2(double m00, double m01, double m10, double m11) const;
	double det3x3(double m00, double m01, double m02, 
				  double m10, double m11, double m12,
				  double m20, double m21, double m22) const;
	double det4x4(double m00, double m01, double m02, double m03,
				  double m10, double m11, double m12, double m13,
				  double m20, double m21, double m22, double m23,
				  double m30, double m31, double m32, double m33) const;
};
