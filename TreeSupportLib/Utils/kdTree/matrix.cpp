#include <math.h>

#include "Vector.h"
#include "matrix.h"

int Double2Int(double a)
{
	return (int)(a+0.5);
}

double CMatrix::tolerance = 1.0e-6; 

CMatrix::CMatrix(int aNrRows, int aNrColumns)
{
	m_iRow=aNrRows;   m_iColumn=aNrColumns; 
	values=new double[m_iRow*m_iColumn];
	for(int i=0; i<m_iRow; i++)
		for(int j=0; j<m_iColumn; j++)
			values[i*m_iColumn+j]=0.0;
}

CMatrix::CMatrix(void)
{
	m_iRow=4;   m_iColumn=4;
	values=new double[m_iRow*m_iColumn];
	for(int i=0; i<m_iRow; i++)
		for(int j=0; j<m_iColumn; j++)
			values[i*m_iColumn+j]=0.0;
}

CMatrix::CMatrix(const CMatrix &aMatrix)
{
	m_iColumn=aMatrix.m_iColumn; m_iRow=aMatrix.m_iRow;
	values=new double[m_iRow*m_iColumn];
    for(int i=0;i<m_iRow; i++)
	   for(int j=0; j<m_iColumn;j++)
		   values[i*m_iColumn+j]=aMatrix.values[i*m_iColumn+j];
}

CMatrix::~CMatrix(void)
{
	if(values!=NULL)
	{
		delete []values;	values = NULL;
	}
}

double CMatrix::Max_Element(int &ir, int &ic)
{
	double result = values[0];	ir = 0;	ic = 0;
	for(int i=0;i<m_iRow; i++)
		for(int j=0; j<m_iColumn;j++)
			if(result < values[i*m_iColumn+j])
			{
				result = values[i*m_iColumn+j];	ir = i;	ic = j;
			}

	return result;
}

double CMatrix::AbsMax_Element(int &ir, int &ic)	// return row and column of the element
{
	double result = fabs(values[0]);	ir = 0;	ic = 0;
	for(int i=0;i<m_iRow; i++)
		for(int j=0; j<m_iColumn;j++)
			if(result < fabs(values[i*m_iColumn+j]))
			{
				result = fabs(values[i*m_iColumn+j]);	ir = i;	ic = j;
			}

	return result;
}

double CMatrix::Min_Element(int &ir, int &ic)
{
	double result = values[0];	ir = 0;	ic = 0;
	for(int i=0;i<m_iRow; i++)
		for(int j=0; j<m_iColumn;j++)
			if(result > values[i*m_iColumn+j])
			{
				result = values[i*m_iColumn+j];	ir = i;	ic = j;
			}

	return result;
}

double CMatrix::AbsMin_Element(int &ir, int &ic)
{
	double result = fabs(values[0]);	ir = 0;	ic = 0;
	for(int i=0;i<m_iRow; i++)
		for(int j=0; j<m_iColumn;j++)
			if(result > fabs(values[i*m_iColumn+j]))
			{
				result = fabs(values[i*m_iColumn+j]);	ir = i;	ic = j;
			}

	return result;
}

void CMatrix::LoadIdentity(void)
{
	for(int i=0;i<m_iRow; i++)
		for(int j=0; j<m_iColumn;j++)
		{
			if(i == j)
				values[i*m_iColumn+j] = 1.0;
			else
				values[i*m_iColumn+j] = 0.0;
		}
}

void CMatrix::LoadZero(void)
{
	for(int i=0;i<m_iRow; i++)
		for(int j=0; j<m_iColumn;j++)
		{
			values[i*m_iColumn+j] = 0.0;
		}
}

CVector CMatrix::getRow(int RowNum) const
{
	CVector result(m_iColumn);
	for(int i=0; i<m_iColumn; i++)
		result[i] = values[RowNum*m_iColumn+i];
	
	return result;
}

CVector CMatrix::getColumn(int ColumnNum) const
{
	CVector result(m_iRow);
	for(int i=0; i<m_iRow; i++)
		result[i] = values[i*m_iColumn+ColumnNum];
	
	return result;
}

void CMatrix::setRow(int RowNum, const CVector &aRow)
{
	if(aRow.NrColumns() != m_iColumn) return;
	for(int i=0; i<m_iColumn; i++)
		values[RowNum*m_iColumn+i] = aRow[i];
}

void CMatrix::setColumn(int ColumnNum, const CVector &aCol)
{
	if(aCol.NrColumns() != m_iRow) return;
	for(int i=0; i<m_iRow; i++)
		values[i*m_iColumn+ColumnNum] = aCol[i];
}

CMatrix &CMatrix::operator= (const CMatrix &aMatrix)
{
	if(m_iColumn != aMatrix.m_iColumn || m_iRow != aMatrix.m_iRow)
	{
		if(values!=NULL)
		{
			delete []values;	values = NULL;
		}

		m_iColumn=aMatrix.m_iColumn; m_iRow=aMatrix.m_iRow;
		values=new double[m_iRow*m_iColumn];
	}

   for(int i=0;i<m_iRow; i++)
	   for(int j=0; j<m_iColumn;j++)
		   values[i*m_iColumn+j]=aMatrix.values[i*m_iColumn+j];

   return *this;
}

CMatrix& CMatrix::operator+= (const CMatrix &aMatrix) 
{
	if(m_iColumn==aMatrix.m_iColumn && m_iRow==aMatrix.m_iRow)
	{
		for(int i=0;i<m_iRow;i++)
			for(int j=0; j<m_iColumn; j++)
				values[i*m_iColumn+j]+=aMatrix.values[i*m_iColumn+j];
	}
	return (*this);
}

CMatrix &CMatrix::operator-= (const CMatrix &aMatrix) 
{
	if(m_iColumn==aMatrix.m_iColumn && m_iRow==aMatrix.m_iRow)
	{
		for(int i=0;i<m_iRow;i++)
			for(int j=0; j<m_iColumn; j++)
				values[i*m_iColumn+j]-=aMatrix.values[i*m_iColumn+j];
	}
	return (*this);
}

CMatrix& CMatrix::operator*= (const double num) 
{
	for(int i=0;i<m_iRow;i++)
		for(int j=0;j<m_iColumn;j++)
			values[i*m_iColumn+j]=values[i*m_iColumn+j]*num;
	return (*this);
}

CMatrix& CMatrix::operator/= (const double num) 
{
	if(fabs(num)<0.00001) return (*this);

	for(int i=0;i<m_iRow;i++)
		for(int j=0;j<m_iColumn;j++)
			values[i*m_iColumn+j]=values[i*m_iColumn+j]/num;
	return (*this);
}

CMatrix CMatrix::operator+ (const CMatrix &aMatrix) const
{
	CMatrix result(*this);
	if(m_iColumn==aMatrix.m_iColumn && m_iRow==aMatrix.m_iRow)
	{
		for(int i=0;i<result.m_iRow;i++)
			for(int j=0; j<result.m_iColumn; j++)
				result.values[i*m_iColumn+j]+=aMatrix.values[i*m_iColumn+j];
	}
	return result;
}

CMatrix CMatrix::operator- (const CMatrix &aMatrix) const
{
	CMatrix result(*this);
	if(m_iColumn==aMatrix.m_iColumn && m_iRow==aMatrix.m_iRow)
	{
		for(int i=0;i<result.m_iRow;i++)
			for(int j=0; j<result.m_iColumn; j++)
				result.values[i*m_iColumn+j]-=aMatrix.values[i*m_iColumn+j];
	}
	return result;
}

CMatrix CMatrix::operator* (const double num) const
{
	CMatrix result(*this);
	for(int i=0;i<result.m_iRow;i++)
		for(int j=0;j<result.m_iColumn;j++)
			result.values[i*m_iColumn+j]=values[i*m_iColumn+j]*num;
	return result;
}

CMatrix CMatrix::operator/ (const double num) const
{
	CMatrix result(*this);
	if(fabs(num)<0.00001) return result;

	for(int i=0;i<result.m_iRow;i++)
		for(int j=0;j<result.m_iColumn;j++)
			result.values[i*m_iColumn+j]=values[i*m_iColumn+j]/num;
	return result;
}

CMatrix CMatrix::operator* (const CMatrix &aMatrix) const
{
	CMatrix result(m_iRow, aMatrix.m_iColumn);

	if(m_iColumn!=aMatrix.m_iRow) return result;

	for(int i=0;i<result.m_iRow;i++)
		for(int j=0;j<result.m_iColumn;j++)
			for(int k=0;k<m_iColumn;k++)
				result(i, j)+=values[i*m_iColumn+k] * aMatrix(k,j);

	return result;
}

CVector CMatrix::operator* (const CVector &aVector) const
{
	CVector result(m_iRow);
	if(m_iColumn!=aVector.m_iColumn) return result;

	for(int i=0;i<result.m_iColumn;i++)
		for(int j=0;j<m_iColumn;j++)
			result.values[i]+=values[i*m_iColumn+j]*aVector.values[j];
	return result;
}

CMatrix CMatrix::Trans(void) const
{
	CMatrix result(m_iColumn, m_iRow);
	for(int i=0;i<result.m_iRow;i++)
		for(int j=0;j<result.m_iColumn;j++)
			result(i,j)=values[j*m_iColumn+i];
	return result;
}

// Use Gauss-Jordan algorithm in P256 of << Numberic analysis >>
CMatrix CMatrix::Inverse(void) const
{
	CMatrix result(*this);
	double det = Det();
    // if the determinant is zero, then the inverse matrix is not unique.
	if(m_iRow!=m_iColumn || m_iColumn < 1 || fabs(det) < tolerance) return result;
	
	// inv(A) = adj(A)/det(A)
	// adj(A): Mij = (-1)i+j
	if(m_iColumn == 1) 
	{ 
		result(0, 0) = 1.0/det;
	} 
	else if (m_iColumn == 2) 
	{
		// calculate the adjoint matrix 
		CMatrix adjMat = Adjoint2x2();
		// scale the adjoint matrix to get the inverse
 		result = adjMat/det;
	} 
	else if (m_iColumn == 3) 
	{
		// calculate the adjoint matrix 
		CMatrix adjMat = Adjoint3x3();
		// scale the adjoint matrix to get the inverse
 		result = adjMat/det;
	}
	else if (m_iColumn == 4) 
	{
		// calculate the adjoint matrix 
		CMatrix adjMat = Adjoint4x4();
		// scale the adjoint matrix to get the inverse
 		result = adjMat/det;
	}
	else
	{
		// not tested
		//CVector Ip(m_iRow);
		//CVector m(m_iRow);
		//double det,C0;   // |A|
		//// first Step:
		//det=1.0;

		//for(int k=0;k<m_iRow;k++)
		//{
		//	// second Step:
		//	Ip.values[k]=k;  C0=result(k, k);
		//	for(int i=k+1;i<m_iRow;i++)
		//	{
		//		if(fabs(result(Double2Int(Ip.values[k]),k))<fabs(result(i, k)))
		//		{   
		//			C0=result(i,k); 
		//			Ip.values[k]=i;     
		//		}
		//	}
		//	// third Step:
		//	//assert(fabs(C0) > tolerance);   // otherwise A has no inv
		//	// fourth Step:
		//	if(Ip.values[k]!=k)
		//	{
		//		for(int j=0;j<m_iColumn;j++)
		//		{   
		//			double tem = result(k,j);
		//			result(k,j)=result(Double2Int(Ip.values[k]),j);	
		//			result(Double2Int(Ip.values[k]),j)=tem;
		//		}
		//	}
		//	// fifth Step:
		//	det*=C0;
		//	// sixth Step:
		//	result(k,k)=1.0/C0;

		//	double h=1.0/C0;
		//	for(i=0;i<m_iColumn;i++)
		//	{
		//		if(i!=k)
		//		{    
		//			m.values[i]=-result(i,k)*h;		
		//			result(i,k)=m.values[i];	
		//		}
		//	}
		//	// seventh Step:
		//	for(i=0;i<m_iRow;i++)
		//	{
		//		if(i!=k)
		//			for(int j=0;j<m_iColumn;j++)
		//				if(j!=k)	
		//					result(i,j)+=m.values[i]*result(k,j);
		//	}
		//	// eighth Step:
		//	for(int j=0;j<m_iColumn;j++)
		//	{
		//		if(j!=k)	
		//			result(k,j)*=h;
		//	}
		//}
		//// ninth Step:
		//for(k=m_iRow-2;k>=0;k--)
		//{	
		//	if(Ip.values[k]!=k)
		//		for(int i=0;i<m_iRow;i++)
		//		{
		//			double tem = result(i,k);
		//			result(i,k)=result(i, Double2Int(Ip.values[k]));	
		//			result(i, Double2Int(Ip.values[k]))=tem;
		//		}
		//}
	}
	return result;
}

CMatrix CMatrix::Adjoint2x2(void) const
{
	CMatrix result(*this);

	result.values[0*m_iColumn+0] = values[1*m_iColumn+1];		
	result.values[0*m_iColumn+1] =-values[1*m_iColumn+0];

	result.values[1*m_iColumn+0] =-values[0*m_iColumn+1];		
	result.values[1*m_iColumn+1] = values[0*m_iColumn+0];

	return (result.Trans());
}

CMatrix CMatrix::Adjoint3x3(void) const
{
	CMatrix result(*this);

	result.values[0*m_iColumn+0] = det2x2(values[1*m_iColumn+1], values[1*m_iColumn+2], 
										  values[2*m_iColumn+1], values[2*m_iColumn+2]);		
	result.values[0*m_iColumn+1] =-det2x2(values[1*m_iColumn+0], values[1*m_iColumn+2],
										  values[2*m_iColumn+0], values[2*m_iColumn+2]);
	result.values[0*m_iColumn+2] = det2x2(values[1*m_iColumn+0], values[1*m_iColumn+1], 
										  values[2*m_iColumn+0], values[2*m_iColumn+1]);

	result.values[1*m_iColumn+0] =-det2x2(values[0*m_iColumn+1], values[0*m_iColumn+2], 
										  values[2*m_iColumn+1], values[2*m_iColumn+2]);		
	result.values[1*m_iColumn+1] = det2x2(values[0*m_iColumn+0], values[0*m_iColumn+2], 
										  values[2*m_iColumn+0], values[2*m_iColumn+2]);
	result.values[1*m_iColumn+2] =-det2x2(values[0*m_iColumn+0], values[0*m_iColumn+1], 
										  values[2*m_iColumn+0], values[2*m_iColumn+1]);
 
	result.values[2*m_iColumn+0] = det2x2(values[0*m_iColumn+1], values[0*m_iColumn+2], 
										  values[1*m_iColumn+1], values[1*m_iColumn+2]);		
	result.values[2*m_iColumn+1] =-det2x2(values[0*m_iColumn+0], values[0*m_iColumn+2], 
										  values[1*m_iColumn+0], values[1*m_iColumn+2]);
	result.values[2*m_iColumn+2] = det2x2(values[0*m_iColumn+0], values[0*m_iColumn+1], 
										  values[1*m_iColumn+0], values[1*m_iColumn+1]);

	return (result.Trans());
}

//Calculate the adjoint of a 4x4 matrix
//Let a    denote the minor determinant of matrix A obtained by 
//     ij
//Deleting the ith row and jth column from A.
//               i+j
//Let  b   = (-1)    a
//      ij            ji
//The matrix B = (b  ) is the adjoint of A
//                 ij
CMatrix CMatrix::Adjoint4x4(void) const
{
	CMatrix result(*this);

	result.values[0*m_iColumn+0] = det3x3( values[1*m_iColumn+1], values[1*m_iColumn+2], values[1*m_iColumn+3], 
								  values[2*m_iColumn+1], values[2*m_iColumn+2], values[2*m_iColumn+3], 
								  values[3*m_iColumn+1], values[3*m_iColumn+2], values[3*m_iColumn+3]);		
	result.values[0*m_iColumn+1] =-det3x3( values[1*m_iColumn+0], values[1*m_iColumn+2], values[1*m_iColumn+3], 
								  values[2*m_iColumn+0], values[2*m_iColumn+2], values[2*m_iColumn+3], 
								  values[3*m_iColumn+0], values[3*m_iColumn+2], values[3*m_iColumn+3]);
	result.values[0*m_iColumn+2] = det3x3( values[1*m_iColumn+0], values[1*m_iColumn+1], values[1*m_iColumn+3], 
								  values[2*m_iColumn+0], values[2*m_iColumn+1], values[2*m_iColumn+3], 
								  values[3*m_iColumn+0], values[3*m_iColumn+1], values[3*m_iColumn+3]);
	result.values[0*m_iColumn+3] =-det3x3( values[1*m_iColumn+0], values[1*m_iColumn+1], values[1*m_iColumn+2], 
								  values[2*m_iColumn+0], values[2*m_iColumn+1], values[2*m_iColumn+2], 
								  values[3*m_iColumn+0], values[3*m_iColumn+1], values[3*m_iColumn+2]);

	result.values[1*m_iColumn+0] =-det3x3( values[0*m_iColumn+1], values[0*m_iColumn+2], values[0*m_iColumn+3], 
								  values[2*m_iColumn+1], values[2*m_iColumn+2], values[2*m_iColumn+3], 
								  values[3*m_iColumn+1], values[3*m_iColumn+2], values[3*m_iColumn+3]);		
	result.values[1*m_iColumn+1] = det3x3( values[0*m_iColumn+0], values[0*m_iColumn+2], values[0*m_iColumn+3], 
								  values[2*m_iColumn+0], values[2*m_iColumn+2], values[2*m_iColumn+3], 
								  values[3*m_iColumn+0], values[3*m_iColumn+2], values[3*m_iColumn+3]);
	result.values[1*m_iColumn+2] =-det3x3( values[0*m_iColumn+0], values[0*m_iColumn+1], values[0*m_iColumn+3], 
								  values[2*m_iColumn+0], values[2*m_iColumn+1], values[2*m_iColumn+3], 
								  values[3*m_iColumn+0], values[3*m_iColumn+1], values[3*m_iColumn+3]);
	result.values[1*m_iColumn+3] = det3x3( values[0*m_iColumn+0], values[0*m_iColumn+1], values[0*m_iColumn+2], 
								  values[2*m_iColumn+0], values[2*m_iColumn+1], values[2*m_iColumn+2], 
								  values[3*m_iColumn+0], values[3*m_iColumn+1], values[3*m_iColumn+2]);
 
	result.values[2*m_iColumn+0] = det3x3( values[0*m_iColumn+1], values[0*m_iColumn+2], values[0*m_iColumn+3], 
								  values[1*m_iColumn+1], values[1*m_iColumn+2], values[1*m_iColumn+3], 
								  values[3*m_iColumn+1], values[3*m_iColumn+2], values[3*m_iColumn+3]);		
	result.values[2*m_iColumn+1] =-det3x3( values[0*m_iColumn+0], values[0*m_iColumn+2], values[0*m_iColumn+3], 
								  values[1*m_iColumn+0], values[1*m_iColumn+2], values[1*m_iColumn+3], 
								  values[3*m_iColumn+0], values[3*m_iColumn+2], values[3*m_iColumn+3]);
	result.values[2*m_iColumn+2] = det3x3( values[0*m_iColumn+0], values[0*m_iColumn+1], values[0*m_iColumn+3], 
								  values[1*m_iColumn+0], values[1*m_iColumn+1], values[1*m_iColumn+3], 
								  values[3*m_iColumn+0], values[3*m_iColumn+1], values[3*m_iColumn+3]);
	result.values[2*m_iColumn+3] =-det3x3( values[0*m_iColumn+0], values[0*m_iColumn+1], values[0*m_iColumn+2], 
								  values[1*m_iColumn+0], values[1*m_iColumn+1], values[1*m_iColumn+2], 
								  values[3*m_iColumn+0], values[3*m_iColumn+1], values[3*m_iColumn+2]);

	result.values[3*m_iColumn+0] =-det3x3( values[0*m_iColumn+1], values[0*m_iColumn+2], values[0*m_iColumn+3], 
								  values[1*m_iColumn+1], values[1*m_iColumn+2], values[1*m_iColumn+3], 
								  values[2*m_iColumn+1], values[2*m_iColumn+2], values[2*m_iColumn+3]);		
	result.values[3*m_iColumn+1] = det3x3( values[0*m_iColumn+0], values[0*m_iColumn+2], values[0*m_iColumn+3], 
								  values[1*m_iColumn+0], values[1*m_iColumn+2], values[1*m_iColumn+3], 
								  values[2*m_iColumn+0], values[2*m_iColumn+2], values[2*m_iColumn+3]);
	result.values[3*m_iColumn+2] =-det3x3( values[0*m_iColumn+0], values[0*m_iColumn+1], values[0*m_iColumn+3], 
								  values[1*m_iColumn+0], values[1*m_iColumn+1], values[1*m_iColumn+3], 
								  values[2*m_iColumn+0], values[2*m_iColumn+1], values[2*m_iColumn+3]);
	result.values[3*m_iColumn+3] = det3x3( values[0*m_iColumn+0], values[0*m_iColumn+1], values[0*m_iColumn+2], 
								  values[1*m_iColumn+0], values[1*m_iColumn+1], values[1*m_iColumn+2], 
								  values[2*m_iColumn+0], values[2*m_iColumn+1], values[2*m_iColumn+2]);

	return (result.Trans());
}

// determinate of matrix
double CMatrix::Det(void) const
{
	double result = 0.0;
	if(m_iColumn!=m_iRow || m_iColumn < 1) return result;
	
	if(m_iColumn == 1) 
	{ 
		result = values[0*m_iColumn+0];
	} 
	else if (m_iColumn == 2) 
	{
		result = det2x2(values[0*m_iColumn+0], values[0*m_iColumn+1],
						values[1*m_iColumn+0], values[1*m_iColumn+1]);
	} 
	else if (m_iColumn == 3) 
	{
		result = det3x3(values[0*m_iColumn+0], values[0*m_iColumn+1], values[0*m_iColumn+2],
						values[1*m_iColumn+0], values[1*m_iColumn+1], values[1*m_iColumn+2],
						values[2*m_iColumn+0], values[2*m_iColumn+1], values[2*m_iColumn+2]);
	} 
	else if (m_iColumn == 4) 
	{
		result = det4x4(values[0*m_iColumn+0], values[0*m_iColumn+1], values[0*m_iColumn+2], values[0*m_iColumn+3],
						values[1*m_iColumn+0], values[1*m_iColumn+1], values[1*m_iColumn+2], values[1*m_iColumn+3],
						values[2*m_iColumn+0], values[2*m_iColumn+1], values[2*m_iColumn+2], values[2*m_iColumn+3],
						values[3*m_iColumn+0], values[3*m_iColumn+1], values[3*m_iColumn+2], values[3*m_iColumn+3]);
	}
	else
 	{
		// not developed
		//int i,j,j1,j2;
		//det = 0;
		//double **m = NULL;
		//for (j1=0;j1<n;j1++) 
		//{
		//	m = malloc((n-1)*sizeof(double *));
		//	for (i=0;i<n-1;i++)
		//		m[i] = malloc((n-1)*sizeof(double));
		//	for (i=1;i<n;i++) 
		//	{
		//		j2 = 0;
		//		for (j=0;j<n;j++) 
		//		{
		//			if (j == j1)
		//				continue;
		//			m[i-1*m_iColumn+j2] = a[i*m_iColumn+j];
		//			j2++;
		//		}
		//	}
		//	det += pow(-1.0,1.0+j1+1.0) * a[0*m_iColumn+j1] * Determinant(m,n-1);
		//	for (i=0;i<n-1;i++)
		//		free(m[i]);
		//	free(m);
		//}
	}
	return(result);
}

// calculate the determinant of a 2x2 matrix.
double CMatrix::det2x2(double m00, double m01, double m10, double m11) const
{
    double ans;
    ans = m00 * m11 - m01 * m10;
    return ans;
}

// calculate the determinant of a 3x3 matrix.
double CMatrix::det3x3(double m00, double m01, double m02, 
					   double m10, double m11, double m12,
					   double m20, double m21, double m22) const
{
    double ans;
    ans = m00 * det2x2( m11, m12, m21, m22 )
        - m10 * det2x2( m01, m02, m21, m22 )
        + m20 * det2x2( m01, m02, m11, m12 );
    return ans;
}

// calculate the determinant of a 4x4 matrix.
double CMatrix::det4x4(double m00, double m01, double m02, double m03,
					   double m10, double m11, double m12, double m13,
					   double m20, double m21, double m22, double m23,
					   double m30, double m31, double m32, double m33) const
{
	double ans;
    ans = m00 * det3x3( m11, m12, m13, m21, m22, m23, m31, m32, m33)
        - m10 * det3x3( m01, m02, m03, m21, m22, m23, m31, m32, m33)
        + m20 * det3x3( m01, m02, m03, m11, m12, m13, m31, m32, m33)
        - m30 * det3x3( m01, m02, m03, m11, m12, m13, m21, m22, m23);
    return ans;
}
