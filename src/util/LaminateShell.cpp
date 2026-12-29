//
// This file is released under the terms of the NASA Open Source Agreement (NOSA)
// version 1.3 as detailed in the LICENSE file which accompanies this software.
//

// LaminateShell.cpp
//
//////////////////////////////////////////////////////////////////////

#include "LaminateShell.h"

#include <cmath>

using Eigen::Matrix2d;
using Eigen::Matrix3d;
using Eigen::Vector3d;

// In-plane stiffness and thermal expansion of a ply in laminate axes, and its transverse shear compliance.
static void RotatePly( const LaminatePly &ply, Matrix3d &Qbar, Vector3d &alphabar, Matrix2d &Sshear )
{
    const double theta = ply.m_Theta * std::atan( 1.0 ) / 45.0;
    double c = std::cos( theta );
    double s = std::sin( theta );

    // Keep plies at multiples of 90 deg exactly free of coupling.
    if ( std::abs( c ) < 1e-12 )
    {
        c = 0.0;
    }
    if ( std::abs( s ) < 1e-12 )
    {
        s = 0.0;
    }

    const double denom = 1.0 - ply.m_nu12 * ply.m_nu12 * ply.m_E2 / ply.m_E1;

    Matrix3d Q;
    Q << ply.m_E1 / denom,              ply.m_nu12 * ply.m_E2 / denom, 0.0,
         ply.m_nu12 * ply.m_E2 / denom, ply.m_E2 / denom,              0.0,
         0.0,                           0.0,                           ply.m_G12;

    // Engineering strain in laminate axes to ply axes.  Its transpose takes stress the other way.
    Matrix3d T;
    T <<       c * c,       s * s,         c * s,
               s * s,       c * c,        -c * s,
        -2.0 * c * s, 2.0 * c * s, c * c - s * s;

    Qbar = T.transpose() * Q * T;

    alphabar << c * c * ply.m_A1 + s * s * ply.m_A2,
                s * s * ply.m_A1 + c * c * ply.m_A2,
                2.0 * c * s * ( ply.m_A1 - ply.m_A2 );

    const double s13 = 1.0 / ply.m_G13;
    const double s23 = 1.0 / ply.m_G23;
    Sshear << c * c * s13 + s * s * s23, c * s * ( s13 - s23 ),
              c * s * ( s13 - s23 ),     s * s * s13 + c * c * s23;
}

bool LaminateShell::Compute( const std::vector < LaminatePly > &plies )
{
    *this = LaminateShell();

    std::vector < LaminatePly > used;
    double mass = 0.0;
    double t = 0.0;
    for ( const LaminatePly &ply : plies )
    {
        if ( ply.m_Thickness == 0.0 )
        {
            continue;
        }

        const bool ok = ply.m_Thickness > 0.0 && ply.m_E1 > 0.0 && ply.m_E2 > 0.0 && ply.m_G12 > 0.0 &&
                        ply.m_G13 > 0.0 && ply.m_G23 > 0.0 &&
                        ply.m_nu12 * ply.m_nu12 * ply.m_E2 < ply.m_E1;
        if ( !ok )
        {
            return false;
        }

        t += ply.m_Thickness;
        mass += ply.m_Thickness * ply.m_Density;
        used.push_back( ply );
    }

    const size_t n = used.size();
    if ( n == 0 )
    {
        return false;
    }

    std::vector < Matrix3d > Qbar( n );
    std::vector < Matrix2d > Sshear( n );
    std::vector < double > z( n + 1 );
    z[0] = -0.5 * t;

    Vector3d NT = Vector3d::Zero();
    Vector3d MT = Vector3d::Zero();
    Vector3d KT = Vector3d::Zero();

    for ( size_t k = 0; k < n; k++ )
    {
        z[k + 1] = z[k] + used[k].m_Thickness;

        Vector3d alphabar;
        RotatePly( used[k], Qbar[k], alphabar, Sshear[k] );

        const double za = z[k];
        const double zb = z[k + 1];
        const double w0 = zb - za;
        const double w1 = ( zb * zb - za * za ) / 2.0;
        const double w2 = ( zb * zb * zb - za * za * za ) / 3.0;

        m_A += w0 * Qbar[k];
        m_B += w1 * Qbar[k];
        m_D += w2 * Qbar[k];

        const Vector3d qa = Qbar[k] * alphabar;
        NT += w0 * qa;
        MT += w1 * qa;
        KT += w2 * qa;
    }

    // What is left of B in a symmetric layup is roundoff.
    m_Coupled = m_B.cwiseAbs().maxCoeff() > 1e-6 * t * m_A.cwiseAbs().maxCoeff();
    if ( !m_Coupled )
    {
        m_B.setZero();
    }

    // Transverse shear.  Equilibrium gives the shear stress per unit shear force in each direction, g( z ), and its
    // strain energy gives the compliance.  This is 5/6 G t for one layer, and close to G d^2 / t_core for a sandwich.
    double zn[2], Dn[2];
    double first[2] = { 0.0, 0.0 };    // Integral of Qbar_ii ( s - zn ) up to the bottom of the ply.
    for ( int i = 0; i < 2; i++ )
    {
        zn[i] = m_B( i, i ) / m_A( i, i );
        Dn[i] = m_D( i, i ) - m_B( i, i ) * zn[i];
    }

    // Three Gauss points integrate the product of two quadratics exactly.
    const double gp[3] = { -std::sqrt( 0.6 ), 0.0, std::sqrt( 0.6 ) };
    const double gw[3] = { 5.0 / 9.0, 8.0 / 9.0, 5.0 / 9.0 };

    Matrix2d comp = Matrix2d::Zero();
    for ( size_t k = 0; k < n; k++ )
    {
        const double half = 0.5 * ( z[k + 1] - z[k] );
        const double mid = 0.5 * ( z[k + 1] + z[k] );

        for ( int ig = 0; ig < 3; ig++ )
        {
            const double zg = mid + half * gp[ig];
            double g[2];
            for ( int i = 0; i < 2; i++ )
            {
                const double a = z[k] - zn[i];
                const double b = zg - zn[i];
                g[i] = -( first[i] + Qbar[k]( i, i ) * ( b * b - a * a ) / 2.0 ) / Dn[i];
            }

            for ( int i = 0; i < 2; i++ )
            {
                for ( int j = 0; j < 2; j++ )
                {
                    comp( i, j ) += half * gw[ig] * g[i] * g[j] * Sshear[k]( i, j );
                }
            }
        }

        for ( int i = 0; i < 2; i++ )
        {
            const double a = z[k] - zn[i];
            const double b = z[k + 1] - zn[i];
            first[i] += Qbar[k]( i, i ) * ( b * b - a * a ) / 2.0;
        }
    }

    m_ShearCoupled = std::abs( comp( 0, 1 ) ) > 1e-6 * std::sqrt( comp( 0, 0 ) * comp( 1, 1 ) );
    if ( !m_ShearCoupled )
    {
        comp( 0, 1 ) = 0.0;
        comp( 1, 0 ) = 0.0;
    }
    m_H = comp.inverse();

    m_AlphaA = m_A.ldlt().solve( NT );
    m_AlphaD = m_D.ldlt().solve( KT );
    if ( m_Coupled )
    {
        // B can be singular, so take the smallest coefficients that give the thermal moment.
        Eigen::CompleteOrthogonalDecomposition < Matrix3d > cod;
        cod.setThreshold( 1e-6 );
        cod.compute( m_B );
        m_AlphaB = cod.solve( MT );
    }

    m_Thickness = t;
    m_Density = mass / t;

    m_Valid = m_A.allFinite() && m_B.allFinite() && m_D.allFinite() && m_H.allFinite() &&
              m_AlphaA.allFinite() && m_AlphaB.allFinite() && m_AlphaD.allFinite();
    return m_Valid;
}

Matrix3d LaminateShell::ReducedD() const
{
    if ( !m_Coupled )
    {
        return m_D;
    }

    Matrix3d Ds = m_D - m_B * m_A.ldlt().solve( m_B );
    return 0.5 * ( Ds + Ds.transpose() );
}
