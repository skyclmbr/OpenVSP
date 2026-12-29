//
// This file is released under the terms of the NASA Open Source Agreement (NOSA)
// version 1.3 as detailed in the LICENSE file which accompanies this software.
//

// LaminateShell.h: shell section stiffness of a layered plate, from classical lamination theory.
//
//////////////////////////////////////////////////////////////////////

#if !defined(LAMINATESHELL__INCLUDED_)
#define LAMINATESHELL__INCLUDED_

#include <Eigen/Dense>
#include <vector>

// One layer.  Theta is the angle in degrees from the laminate x axis to the layer's 1 axis, positive about +z.
struct LaminatePly
{
    double m_Thickness = 0;
    double m_Theta = 0;
    double m_E1 = 0;
    double m_E2 = 0;
    double m_nu12 = 0;
    double m_G12 = 0;
    double m_G13 = 0;
    double m_G23 = 0;
    double m_Density = 0;
    double m_A1 = 0;
    double m_A2 = 0;
};

// Force and moment resultants of a layered plate about its mid-thickness.  The first ply is on the -z side.
//     N = m_A * strain + m_B * curvature,  M = m_B * strain + m_D * curvature,  Q = m_H * shear strain
// with stress and strain ordered x, y, xy, and transverse shear xz, yz.
class LaminateShell
{
public:
    // Returns false, leaving the section invalid, if a ply has no usable thickness or stiffness.
    bool Compute( const std::vector < LaminatePly > &plies );

    bool IsValid() const
    {
        return m_Valid;
    }

    // Does in-plane load bend the laminate?
    bool IsCoupled() const
    {
        return m_Coupled;
    }

    // Does shear along x strain the laminate along y?
    bool IsShearCoupled() const
    {
        return m_ShearCoupled;
    }

    // Bending stiffness with no in-plane load, D - B A^-1 B.
    Eigen::Matrix3d ReducedD() const;

    double m_Thickness = 0;
    double m_Density = 0;    // Mass per area over thickness

    Eigen::Matrix3d m_A = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d m_B = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d m_D = Eigen::Matrix3d::Zero();
    Eigen::Matrix2d m_H = Eigen::Matrix2d::Zero();

    // Thermal expansion coefficients that go with A, B and D.
    Eigen::Vector3d m_AlphaA = Eigen::Vector3d::Zero();
    Eigen::Vector3d m_AlphaB = Eigen::Vector3d::Zero();
    Eigen::Vector3d m_AlphaD = Eigen::Vector3d::Zero();

protected:
    bool m_Valid = false;
    bool m_Coupled = false;
    bool m_ShearCoupled = false;
};

#endif // !defined(LAMINATESHELL__INCLUDED_)
