//
// This file is released under the terms of the NASA Open Source Agreement (NOSA)
// version 1.3 as detailed in the LICENSE file which accompanies this software.
//

// APITestSuite.h: Unit tests for geom_api
// N. Brake
//
//////////////////////////////////////////////////////////////////////

#if !defined(VSPAPITESTSUITE__INCLUDED_)
#define VSPAPITESTSUITE__INCLUDED_


#include "cpptest.h"

class APITestSuite : public Test::Suite
{
public:
    APITestSuite()
    {
        // General
        TEST_ADD( APITestSuite::CheckSetup )
        // Geometry manipulation
        TEST_ADD( APITestSuite::CreateGeometry )
        TEST_ADD( APITestSuite::CopyPasteSetTest )
        TEST_ADD( APITestSuite::ChangePodParams )
        TEST_ADD( APITestSuite::CopyPasteGeometry )
        // Analysis
        TEST_ADD( APITestSuite::CheckAnalysisMgr )
        TEST_ADD( APITestSuite::TestAnalysesWithPod )

        // Export
        TEST_ADD( APITestSuite::TestDXFExport )
        TEST_ADD( APITestSuite::TestSVGExport )
        TEST_ADD( APITestSuite::TestFacetExport )
        // Save and Load
        TEST_ADD( APITestSuite::TestSaveLoad )
        TEST_ADD( APITestSuite::TestAirfoilExportStations )
        TEST_ADD( APITestSuite::TestFailedReadKeepsModel )
        // FEA Mesh
        TEST_ADD( APITestSuite::TestFEAMesh )
        TEST_ADD( APITestSuite::TestFEALaminateExport )
        TEST_ADD( APITestSuite::TestFEABushProperty )
        TEST_ADD( APITestSuite::TestFEAConnectionTypes )
        TEST_ADD( APITestSuite::TestFEALocalHardpoint )
        TEST_ADD( APITestSuite::TestFEABeamMidNodeSPC )
        TEST_ADD( APITestSuite::TestFEALoadAttach )
        // XSec
        TEST_ADD( APITestSuite::TestEditXSec )
    }

private:
    // General
    void CheckSetup();
    // Geometry manipulation
    void CreateGeometry();
    void CopyPasteSetTest();
    void ChangePodParams();
    void CopyPasteGeometry();
    // Analysis
    void CheckAnalysisMgr();
    void TestAnalysesWithPod();
    // Export
    void TestDXFExport();
    void TestSVGExport();
    void TestFacetExport();
    // Save and Load
    void TestSaveLoad();
    void TestAirfoilExportStations();
    void TestFailedReadKeepsModel();
    // FEA Mesh
    void TestFEAMesh();
    void TestFEALaminateExport();
    void TestFEABushProperty();
    void TestFEAConnectionTypes();
    void TestFEALocalHardpoint();
    void TestFEABeamMidNodeSPC();
    void TestFEALoadAttach();
    // XSec
    void TestEditXSec();
};

#endif // !defined(VSPAPITESTSUITE__INCLUDED_)
