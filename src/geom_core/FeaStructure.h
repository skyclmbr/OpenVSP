//
// This file is released under the terms of the NASA Open Source Agreement (NOSA)
// version 1.3 as detailed in the LICENSE file which accompanies this software.
//

// FeaStructure.h
//
// Justin Gravett
//******************************************************************************
//   Derived from FEA Part Class
//   J.R. Gloudemans - 2/14/09
//******************************************************************************
//////////////////////////////////////////////////////////////////////

#ifndef FEASTRUCTURE_INCLUDED_
#define FEASTRUCTURE_INCLUDED_

#include "LaminateShell.h"
#include "VspSurf.h"
#include "Vec3d.h"
#include "Parm.h"
#include "ParmContainer.h"
#include "DrawObj.h"
#include "APIDefines.h"
#include "SubSurface.h"
#include "MeshCommonSettings.h"
#include "GridDensity.h"
#include "BitMask.h"

#define FEA_PART_EXPANSION_FACTOR 1e-4

typedef Eigen::Matrix< long double, 3, 3 > mat3;
typedef Eigen::Matrix< long double, 6, 6 > mat6;
typedef Eigen::Matrix< long double, 3, 1 > vec3;
typedef Eigen::Matrix< long double, 6, 1 > vec6;

using Mat2 = Eigen::Matrix<double,2,2>;
using Vec  = Eigen::VectorXd;

// Forward declaration
class FeaPart;
class FeaPartTrim;
class FeaBC;
class WingGeom;

class FeaStructure : public ParmContainer
{
public:

    FeaStructure( const string& GeomID, int surf_index );
    virtual ~FeaStructure();

    // Recurse into the FEA parts, scaling each part's dimensional Parms by currentScale.
    void Scale( double currentScale );

    virtual void Update();

    virtual void ParmChanged( Parm* parm_ptr, int type );

    virtual xmlNodePtr EncodeXml( xmlNodePtr & node );
    virtual xmlNodePtr DecodeXml( xmlNodePtr & node );

    void SetDrawFlag( bool flag );

    // Number each part's and subsurface's group by where it is in the structure.  Kept as they are added,
    // removed and reordered, as Parms are found by the numbered group.
    void ReSuffixGroupNames();

    void AddFeaPart( FeaPart* fea_part )
    {
        m_FeaPartVec.push_back( fea_part );
        ReSuffixGroupNames();
    }
    FeaPart* AddFeaPart( int type );
    bool ValidFeaPartInd( int ind );
    void DelFeaPart( int ind );
    void ReorderFeaPart( int ind, int action );
    void UpdateFeaParts();
    FeaPart* GetFeaPart( int ind );

    int GetFeaPartIndex( const string &id );

    string GetFeaPartName( int ind );
    vector< FeaPart* > GetFeaPartVec()
    {
        return m_FeaPartVec;
    }
    int GetFeaPartIndex( FeaPart* fea_part );
    int NumFeaParts()
    {
        return m_FeaPartVec.size();
    }

    void FetchAllTrimPlanes( vector < FeaPartTrim * > &trims );

    vector< FeaPart* > GetFeaPartVecType( int type );

    bool FeaPartIsFixPoint( int ind );
    int GetNumFeaFixPoints();

    bool FeaPartIsArray( int ind );

    bool FeaPartIsSkin( int ind );
    bool FeaPartIsTrim( int ind );
    bool FeaPartIsPolyBeam( int ind );
    bool FeaPartIsType( int ind, int type );

    void IndividualizeRibArray( int rib_array_ind );
    void IndividualizeSliceArray( int slice_array_ind );
    void IndividualizeSSLineArray( int ssline_array_ind );

    vector< FeaPart* > InitFeaSkin( );
    FeaPart* GetFeaSkin();

    void UpdateFeaSubSurfs();
    void HighlightFeaParts( const vector < int > &active_ind_vec );
    void RecolorFeaSubSurfs( const vector < int > &active_ind_vec );
    SubSurface* AddFeaSubSurf( int type );
    bool ValidFeaSubSurfInd( int ind );
    void DelFeaSubSurf( int ind );
    SubSurface* GetFeaSubSurf( int ind );
    SubSurface* GetFeaSubSurf( const string &id );
    void ReorderFeaSubSurf( int ind, int action );
    int NumFeaSubSurfs()
    {
        return m_FeaSubSurfVec.size();
    }
    vector< SubSurface* > GetFeaSubSurfVec()
    {
        return m_FeaSubSurfVec;
    }
    void AddFeaSubSurf( SubSurface* sub_surf )
    {
        sub_surf->SetParentContainer( GetID() );
        m_FeaSubSurfVec.push_back( sub_surf );
        ReSuffixGroupNames();
    }

    string GetParentGeomID()
    {
        return m_ParentGeomID;
    }

    // Which Geom this structure is built on.  Everything in it that resolves the parent does so
    // through this ID, so a structure handed from one Geom to another -- or a Geom whose own ID
    // changes -- has to be told, along with every part and subsurface inside it.
    void SetParentGeomID( const string & id );

    int GetFeaStructMainSurfIndx()
    {
        return m_MainSurfIndx;
    }

    void ResetExportFileNames();

    StructSettings* GetStructSettingsPtr()
    {
        return &m_StructSettings;
    }
    GridDensity* GetFeaGridDensityPtr()
    {
        return &m_FeaGridDensity;
    }

    void BuildSuppressList( double tol );

    vector < double > GetUSuppress()
    {
        return m_Usuppress;
    }
    vector < double > GetWSuppress()
    {
        return m_Wsuppress;
    }

    bool PtsOnAnyPlanarPart( const vector < vec3d > &pnts, double tol );

    // Boundary Condition Stuff
    void AddFeaBC( FeaBC* fea_bc )
    {
        m_FeaBCVec.push_back( fea_bc );
        ReSuffixGroupNames();
    }

    FeaBC* AddFeaBC( int type = -1 );

    void DelFeaBC( int ind );

    bool ValidFeaBCInd( int ind );

    FeaBC* GetFeaBC( int ind );

    int GetFeaBCIndex( const string &id );

    int GetFeaBCIndex( FeaBC* fea_bc );

    vector< FeaBC* > GetFeaBCVec()
    {
        return m_FeaBCVec;
    }

    int NumFeaBCs()
    {
        return m_FeaBCVec.size();
    }
    void UpdateFeaBCs();

    void SetDirtyFlag();

protected:

    string m_ParentGeomID;
    int m_MainSurfIndx;
    int m_FeaPartCount; // Counter used for creating unique name for parts
    int m_FeaSubSurfCount; // Counter used for creating unique name for subsurfaces

    vector < double > m_Usuppress;
    vector < double > m_Wsuppress;

    vector < FeaPart* > m_FeaPartVec;

    vector < SubSurface* > m_FeaSubSurfVec;

    vector < FeaBC* > m_FeaBCVec;

    StructSettings m_StructSettings;
    FeaGridDensity m_FeaGridDensity;

};

class FeaPart : public ParmContainer
{
public:

    FeaPart( const string &geomID, const string &structID, int type );
    virtual ~FeaPart();

    // Scale this part's dimensional Parms by currentScale.  The base scales the absolute center
    // location shared by slice-type parts (spars, ribs); other part types override.  Relative /
    // fractional locations are dimensionless and left alone.
    virtual void Scale( double currentScale );

    virtual void Update();
    virtual void UpdateFlags();
    virtual void UpdateSurface() = 0;
    virtual void UpdateOrientation();

    virtual void ParmChanged( Parm* parm_ptr, int type );

    virtual xmlNodePtr EncodeXml( xmlNodePtr & node );
    virtual xmlNodePtr DecodeXml( xmlNodePtr & node );

    virtual void UpdateSymmParts();

    static string GetTypeName( int type );

    virtual bool RefFrameIsBody( int orientation_plane );

    virtual void FetchFeaXFerSurf( vector< XferSurf > &xfersurfs, int compid, const vector < double > &usuppress = std::vector< double >(), const vector < double > &wsuppress = std::vector < double >(), bool splitjoin = true );

    virtual void LoadDrawObjs( std::vector< DrawObj* > & draw_obj_vec );
    virtual void UpdateDrawObjs();
    virtual void SetDrawObjHighlight ( bool highlight );

    virtual int GetType()
    {
        return m_FeaPartType;
    }

    virtual string GetParentGeomID()
    {
        return m_ParentGeomID;
    }
    virtual void SetParentGeomID( const string & id )
    {
        m_ParentGeomID = id;
    }

    virtual vector < VspSurf > GetFeaPartSurfVec()
    {
        return m_FeaPartSurfVec;
    }
    virtual void AddFeaPartSurf( const VspSurf &fea_surf )
    {
        m_FeaPartSurfVec.push_back( fea_surf );
    }
    virtual int NumFeaPartSurfs()
    {
        return m_FeaPartSurfVec.size();
    }
    virtual void DeleteFeaPartSurf( int ind );

    const VspSurf* GetMainSurf();

    virtual bool PtsOnPlanarPart( const vector < vec3d > & pnts, double minlen, int surf_ind = 0 );

    int m_MainSurfIndx;
    IntParm m_IncludedElements; // Deprecated
    BoolParm m_CreateBeamElements;
    IntParm m_KeepDelShellElements;
    BoolParm m_DrawFeaPartFlag;
    IntParm m_AbsRelParmFlag;
    Parm m_AbsCenterLocation;
    Parm m_RelCenterLocation;
    IntParm m_FeaPropertyIndex;
    IntParm m_CapFeaPropertyIndex;
    IntParm m_OrientationType;

    string m_FeaPropertyID;
    string m_CapFeaPropertyID;

    bool m_SurfDirty;

protected:

    void SetDirtyFlags( Parm* parm_ptr );

    int m_FeaPartType;

    string m_ParentGeomID;
    string m_StructID;

    vector < int > m_SymmIndexVec;

    vector < VspSurf > m_FeaPartSurfVec;
    vector < VspSurf > m_MainFeaPartSurfVec;

    vector < DrawObj > m_FeaPartDO;
    vector < DrawObj > m_FeaHighlightDO;
};

class FeaSlice : public FeaPart
{
public:

    FeaSlice( const string &geomID, const string &structID, int type = vsp::FEA_SLICE );
    virtual ~FeaSlice()    {};

    virtual void UpdateSurface();
    virtual void UpdateParmLimits();

    virtual VspSurf ComputeSliceSurf();

    virtual void SetSectionBBox( const BndBox &box )
    {
        m_SectBBox = box;
    }

    virtual void SetCenter( const vec3d &center )
    {
        m_Center = center;
    }

    IntParm m_OrientationPlane;
    IntParm m_RotationAxis;
    Parm m_XRot;
    Parm m_YRot;
    Parm m_ZRot;


protected:

    BndBox m_SectBBox;
    vec3d m_Center;
};

class FeaSpar : public FeaSlice
{
public:

    FeaSpar( const string &geomID, const string &structID, int type = vsp::FEA_SPAR );
    virtual ~FeaSpar()    {};

    virtual void UpdateSurface();
    virtual void UpdateParms();

    virtual void ComputePlanarSurf();

    Parm m_Theta;
    BoolParm m_LimitSparToSectionFlag;
    IntParm m_StartWingSection;
    IntParm m_EndWingSection;
    BoolParm m_BndBoxTrimFlag;
    BoolParm m_UsePercentChord;
    Parm m_PercentRootChord;
    Parm m_PercentTipChord;

private:

    double m_U_sec_min, m_U_sec_max;

};

class PolySparPoint : public ParmContainer
{
public:
    PolySparPoint();

    void Update( WingGeom *wing );

    void ParmChanged( Parm* parm_ptr, int type ) override;

    IntParm m_SpanMode;
    Parm m_Eta;
    Parm m_U01;
    Parm m_U0N;

    Parm m_XoC;
};

class FeaPolySpar : public FeaSlice
{
public:

    FeaPolySpar( const string &geomID, const string &structID, int type = vsp::FEA_POLY_SPAR );
    virtual ~FeaPolySpar();

    virtual xmlNodePtr EncodeXml( xmlNodePtr & node );
    virtual xmlNodePtr DecodeXml( xmlNodePtr & node );

    virtual void UpdateSurface();
    virtual void UpdateParms();

    virtual void ComputePlanarSurf();

    virtual int GetNumPt() const          { return m_SparPointVec.size(); };
    virtual PolySparPoint* AddPt();
    virtual PolySparPoint* InsertPt( int index );
    virtual void DelPt( int index );
    virtual void DelAllPt();
    virtual int MovePt( int index, int reorder_type );

    virtual PolySparPoint * GetPt( int index );
    virtual vector < PolySparPoint* > GetAllPt()      { return m_SparPointVec; };

    // Number the points' groups, with those of the structure's other spars.
    void ReSuffixPoints();
    virtual vector < string > GetAllPtIDVec();

    virtual bool ValidPtIndex( int index );
private:

    vector < PolySparPoint* > m_SparPointVec;

};

class FeaRib : public FeaSlice
{
public:

    FeaRib( const string &geomID, const string &structID, int type = vsp::FEA_RIB );
    virtual ~FeaRib()    {};

    virtual void UpdateSurface();

    virtual void UpdateParmLimits();

    virtual xmlNodePtr EncodeXml( xmlNodePtr & node );
    virtual xmlNodePtr DecodeXml( xmlNodePtr & node );

    double GetRibPerU();
    double GetRibTotalRotation();
    VspSurf ComputeRibSurf();

    void SetPerpendicularEdgeID( const string & ID )
    {
        m_PerpendicularEdgeID = ID;
        m_SurfDirty = true;
    }
    string GetPerpendicularEdgeID()
    {
        return m_PerpendicularEdgeID;
    }

    Parm m_Theta;
    BoolParm m_LimitRibToSectionFlag;
    IntParm m_StartWingSection;
    IntParm m_EndWingSection;
    BoolParm m_BndBoxTrimFlag;
    IntParm m_PerpendicularEdgeType;
    BoolParm m_MatchDihedralFlag;

protected:

    string m_PerpendicularEdgeID;
    double m_PerU;
    double m_TotRot;
    double m_U_sec_min, m_U_sec_max;
    vec3d m_WingNorm;
};

class FeaPolyBeam;

class FeaFixPoint : public FeaPart
{
public:

    FeaFixPoint( const string &geomID, const string &structID, const string &partID, int type = vsp::FEA_FIX_POINT );
    virtual ~FeaFixPoint()    {};

    virtual void Scale( double currentScale );

    virtual void UpdateSurface();
    vector < vec3d > GetPntVec( const double & scale ); // Returns the FeaFixPoint 3D coordinate on each parent surface
    vec2d GetUW(); // Returns the FeaFixPoint UW coordinate on main parent surface

    virtual xmlNodePtr EncodeXml( xmlNodePtr & node );
    virtual xmlNodePtr DecodeXml( xmlNodePtr & node );

    virtual void UpdateDrawObjs();
    virtual void SetDrawObjHighlight ( bool highlight );

    virtual bool PtsOnPlanarPart( const vector < vec3d > & pnts, double minlen, int surf_ind = 0 );

    virtual int NumFeaPartSurfs();
    virtual int NumFixPoints();

    // The unit U, W and N directions of the parent surface (copy isurf) at the point's U, W.
    // False when the point has no parent surface (global XYZ, geom origin or CG types).
    bool GetParentSurfFrame( int isurf, vec3d &uvec, vec3d &wvec, vec3d &nvec );

    // The parent part, when it is a poly beam; else nullptr.  A point on a poly beam is placed at
    // its U along the chain, each segment taking an equal share of U.
    FeaPolyBeam* GetParentPolyBeam();

    // True when this point's position depends on poly beam pbeam_id: it lies on that beam, or on
    // a beam whose chain uses a point that does.  Such a point cannot be one of pbeam_id's points.
    bool DependsOnPolyBeam( const string &pbeam_id, int depth = 0 );

    Parm m_PosU;
    Parm m_PosW;
    BoolParm m_FixPointMassFlag;
    Parm m_FixPointMass;

    IntParm m_MassUnit;

    Parm m_FixPointMass_FEM;

    IntParm m_FixedPointType;

    Parm m_AbsX;
    Parm m_AbsY;
    Parm m_AbsZ;
    Parm m_DeltaX;
    Parm m_DeltaY;
    Parm m_DeltaZ;
    Parm m_DeltaU;
    Parm m_DeltaV;
    Parm m_DeltaN;

    // Local hardpoint: the shell elements around an on-body point take their own property.
    BoolParm m_HardptFlag;
    IntParm m_HardptSizeMode;
    IntParm m_HardptRings;
    Parm m_HardptRadius;
    string m_HardptPropertyID;

    string m_ParentFeaPartID; // Parent FeaPart ID (FeaFixPoint is located on this surface)

    string m_OtherGeomID;

protected:

    bool PlaneAtYZero( piecewise_surface_type & surface ) const;
    bool LessThanY( piecewise_surface_type & surface, double val ) const;

};

// One point of a FeaPolyBeam chain: a fixed point, and which of its symmetric copies is used.
class PolyBeamPoint : public ParmContainer
{
public:
    PolyBeamPoint();

    void ParmChanged( Parm* parm_ptr, int type ) override;

    xmlNodePtr EncodeXml( xmlNodePtr & node ) override;
    xmlNodePtr DecodeXml( xmlNodePtr & node ) override;

    string m_FixPtID;
    IntParm m_SurfIndex;
};

// One beam segment of a FeaPolyBeam chain, from point i to point i + 1.  The segment holds its
// own beam property and orientation, so inserting or deleting points around it leaves it alone.
class PolyBeamSegment : public ParmContainer
{
public:
    PolyBeamSegment();

    void ParmChanged( Parm* parm_ptr, int type ) override;

    xmlNodePtr EncodeXml( xmlNodePtr & node ) override;
    xmlNodePtr DecodeXml( xmlNodePtr & node ) override;

    // Copy the property, orientation and pin flags of another segment.
    void CopySettings( const PolyBeamSegment *other );

    string m_FeaPropertyID;

    IntParm m_NormFrame;   // vsp::FEA_POLY_BEAM_NORM_FRAME
    Parm m_NormX;
    Parm m_NormY;
    Parm m_NormZ;
    BoolParm m_NormFlip;

    // CBAR pin flags: the degrees of freedom (digits 1-6, bar axes) released at end A and end B.
    // Zero for none.  Digits are unique and in increasing order, e.g. 456.
    IntParm m_PinA;
    IntParm m_PinB;

    static int CleanPinFlag( int pin );
};

// A chain of beam segments joining fixed points P0, P1, ... PN in order.  Segment i runs from
// P(i) to P(i+1).  The part has no surface; it is meshed by a line mesher between the points.
class FeaPolyBeam : public FeaPart
{
public:

    FeaPolyBeam( const string &geomID, const string &structID, int type = vsp::FEA_POLY_BEAM );
    virtual ~FeaPolyBeam();

    virtual void Update();
    virtual void UpdateSurface();

    virtual xmlNodePtr EncodeXml( xmlNodePtr & node );
    virtual xmlNodePtr DecodeXml( xmlNodePtr & node );

    virtual void UpdateDrawObjs();
    virtual void SetDrawObjHighlight( bool highlight );

    virtual bool PtsOnPlanarPart( const vector < vec3d > & pnts, double minlen, int surf_ind = 0 )
    {
        return false;
    }

    // A poly beam has no surface, but its beam elements are written as one group (surface 0).
    virtual int NumFeaPartSurfs()
    {
        return 1;
    }

    //==== Chain editing ====//
    int NumPoints() const                   { return ( int )m_PointVec.size(); }
    int NumSegments() const                 { return m_PointVec.size() > 1 ? ( int )m_PointVec.size() - 1 : 0; }

    // Add a point at the end of the chain.  From the second point on, this adds a segment, which
    // takes the settings of the segment before it.
    PolyBeamPoint* AppendPoint( const string &fixpt_id, int surf_index = 0 );

    // Split segment iseg with a new point between its ends.  The first half keeps the segment;
    // the second half is a new segment with the same settings.
    PolyBeamPoint* InsertPoint( int iseg, const string &fixpt_id, int surf_index = 0 );

    // Remove point ipt.  An end point takes its one segment with it.  An inner point joins its
    // two segments into one, which keeps the settings of the segment before the point.
    void DeletePoint( int ipt );
    void DeleteAllPoints();

    PolyBeamPoint* GetPoint( int ipt );
    PolyBeamSegment* GetSegment( int iseg );
    vector < PolyBeamPoint* > GetAllPoints()         { return m_PointVec; }
    vector < PolyBeamSegment* > GetAllSegments()     { return m_SegmentVec; }

    // Set which fixed point (and copy) point ipt uses.
    void SetPoint( int ipt, const string &fixpt_id, int surf_index );

    //==== Geometry ====//
    // The coordinates of point ipt, times scale.  False when its fixed point is missing or has no
    // copy at its index.
    bool GetPointPos( int ipt, double scale, vec3d &pnt );
    bool GetSegmentEnds( int iseg, double scale, vec3d &p0, vec3d &p1 );

    // True when fixed point fixpt_id is one of this chain's points.
    bool UsesFixPoint( const string &fixpt_id ) const;

    // The unit orientation (CBAR v) vector of segment iseg at fraction t from its start.  False
    // when it cannot be found (missing ends, Surface UVN with no parent surface at either end, a
    // zero vector) or when it is parallel to the segment, which NASTRAN cannot use.
    bool CompSegNormal( int iseg, double t, vec3d &norm );

    // The point at fraction u of the chain, each segment taking an equal share: segment k runs
    // from u = k/N to (k+1)/N.  Gives the segment, the fraction t along it and its unit direction.
    bool GetPosAtU( double u, double scale, vec3d &pnt, vec3d &dir, int &iseg, double &t );

    // True when fixed point fixpt_id cannot be added to this chain because it lies on this beam
    // (directly, or through other beams).
    bool FixPointMakesCycle( const string &fixpt_id );

    // True when this beam's position depends on fixed point fixpt_id (it is one of the chain's
    // points, or one of them lies on a beam that does).  Such a beam cannot be that point's parent.
    bool DependsOnFixPoint( const string &fixpt_id, int depth = 0 );

    // Names of the fixed points that lie on this beam.
    vector < string > GetFixPointsOnBeam();

    // The segment drawn highlighted (the one selected in the editor); -1 for none.  Not saved.
    int m_HighlightSeg;

    // Names of the problems with the chain (missing fixed points, zero-length segments).
    vector < string > GetWarnings();

protected:

    void ResuffixChain();

    // Set by an insert or delete that moves fixed points lying on this beam; shown as a warning
    // until the next chain edit.  Not saved.
    void NoteMovedFixPoints();
    string m_EditNote;

    vector < PolyBeamPoint* > m_PointVec;
    vector < PolyBeamSegment* > m_SegmentVec;
};

class FeaPartTrim : public FeaPart
{
public:

    FeaPartTrim( const string &geomID, const string &structID, int type = vsp::FEA_TRIM );
    virtual ~FeaPartTrim();

    virtual void Clear();

    virtual void UpdateSurface();

    virtual xmlNodePtr EncodeXml( xmlNodePtr & node );
    virtual xmlNodePtr DecodeXml( xmlNodePtr & node );

    virtual void UpdateDrawObjs();
    virtual void SetDrawObjHighlight ( bool highlight );

    virtual int CountTrimPlanes();
    virtual void FetchTrimPlanes( vector < vector < vec3d > > &pt, vector < vector < vec3d > > &norm, vector < vector < VspSurf > > &surf, const double & scale );

    virtual bool PtsOnPlanarPart( const vector < vec3d > & pnts, double minlen, int surf_ind = 0 );

    virtual void AddTrimPart( const string &partID );
    virtual void DeleteTrimPart( int indx );
    virtual void RenameParms();

    vector < BoolParm* > m_FlipFlagVec;
    vector < string > m_TrimFeaPartIDVec;
};

class FeaSkin : public FeaPart
{
public:

    FeaSkin( const string &geomID, const string &structID, int type = vsp::FEA_SKIN );
    virtual ~FeaSkin()    {};

    virtual void UpdateSurface();

    void BuildSkinSurf();

    virtual void UpdateDrawObjs()    {}; // Do nothing for skins

    virtual bool PtsOnPlanarPart( const vector < vec3d > & pnts, double minlen, int surf_ind = 0 );

    BoolParm m_RemoveSkinFlag;

    BoolParm m_RemoveRootCapFlag;
    BoolParm m_RemoveTipCapFlag;

    bool m_CapUMinSuccess;
    bool m_CapUMaxSuccess;

    double m_UMax;

protected:


};

class FeaDome : public FeaPart
{
public:

    FeaDome( const string &geomID, const string &structID, int type = vsp::FEA_DOME );
    virtual ~FeaDome()    {};

    virtual void Scale( double currentScale );

    virtual void UpdateSurface();

    void BuildDomeSurf();

    virtual void UpdateDrawObjs();

    virtual bool PtsOnPlanarPart( const vector < vec3d > & pnts, double minlen, int surf_ind = 0 );

    Parm m_Aradius;
    Parm m_Bradius;
    Parm m_Cradius;
    Parm m_XLoc;
    Parm m_YLoc;
    Parm m_ZLoc;
    Parm m_XRot;
    Parm m_YRot;
    Parm m_ZRot;
    BoolParm m_SpineAttachFlag;
    Parm m_USpineLoc;
    BoolParm m_FlipDirectionFlag;

protected:


};

class FeaRibArray : public FeaPart
{
public:

    FeaRibArray( const string &geomID, const string &structID, int type = vsp::FEA_RIB_ARRAY );
    virtual ~FeaRibArray();

    virtual void Scale( double currentScale );

    virtual void UpdateSurface();
    void CalcNumRibs();
    void CreateFeaRibArray();

    virtual FeaRib* AddFeaRib( double center_location, int ind );

    virtual xmlNodePtr EncodeXml( xmlNodePtr & node );
    virtual xmlNodePtr DecodeXml( xmlNodePtr & node );

    virtual bool PtsOnPlanarPart( const vector < vec3d > & pnts, double minlen, int surf_ind = 0 );

    int GetNumRibs()
    {
        return m_NumRibs;
    }

    void SetPerpendicularEdgeID( const string & ID )
    {
        m_PerpendicularEdgeID = ID;
        m_SurfDirty = true;
    }
    string GetPerpendicularEdgeID()
    {
        return m_PerpendicularEdgeID;
    }

    Parm m_RibAbsSpacing;
    Parm m_RibRelSpacing;
    BoolParm m_PositiveDirectionFlag;
    Parm m_AbsStartLocation;
    Parm m_RelStartLocation;
    Parm m_AbsEndLocation;
    Parm m_RelEndLocation;
    Parm m_Theta;
    BoolParm m_LimitArrayToSectionFlag;
    IntParm m_StartWingSection;
    IntParm m_EndWingSection;
    BoolParm m_BndBoxTrimFlag;
    IntParm m_PerpendicularEdgeType;
    BoolParm m_MatchDihedralFlag;

protected:

    int m_NumRibs;

    string m_PerpendicularEdgeID;
};

class FeaSliceArray : public FeaPart
{
public:

    FeaSliceArray( const string &geomID, const string &structID, int type = vsp::FEA_SLICE_ARRAY );
    virtual ~FeaSliceArray()    {};

    virtual void Scale( double currentScale );

    virtual void UpdateSurface();
    void CreateFeaSliceArray();
    void CalcNumSlices();

    virtual FeaSlice* AddFeaSlice( double center_location, int ind );

    virtual bool PtsOnPlanarPart( const vector < vec3d > & pnts, double minlen, int surf_ind = 0 );

    int GetNumSlices()
    {
        return m_NumSlices;
    }

    Parm m_SliceAbsSpacing;
    Parm m_SliceRelSpacing;
    BoolParm m_PositiveDirectionFlag;
    Parm m_AbsStartLocation;
    Parm m_RelStartLocation;
    Parm m_AbsEndLocation;
    Parm m_RelEndLocation;
    IntParm m_OrientationPlane;
    IntParm m_RotationAxis;
    Parm m_XRot;
    Parm m_YRot;
    Parm m_ZRot;

protected:

    int m_NumSlices;

};

class FeaProperty : public ParmContainer
{
public:

    FeaProperty();
    virtual ~FeaProperty();

    virtual void Update();

    virtual xmlNodePtr EncodeXml( xmlNodePtr & node );
    virtual xmlNodePtr DecodeXml( xmlNodePtr & node );

    string GetTypeName( );
    string GetXSecName();

    IntParm m_FeaPropertyType;

    // Units used to specify materials.
    IntParm m_LengthUnit;

    Parm m_Thickness;
    Parm m_CrossSecArea;
    Parm m_Izz;
    Parm m_Iyy;
    Parm m_Izy;
    Parm m_Ixx;
    Parm m_Dim1;
    Parm m_Dim2;
    Parm m_Dim3;
    Parm m_Dim4;
    Parm m_Dim5;
    Parm m_Dim6;
    IntParm m_CrossSectType;
    IntParm m_FeaMaterialIndex;
    string m_FeaMaterialID;


    Parm m_Thickness_FEM;
    Parm m_CrossSecArea_FEM;
    Parm m_Izz_FEM;
    Parm m_Iyy_FEM;
    Parm m_Izy_FEM;
    Parm m_Ixx_FEM;
    Parm m_Dim1_FEM;
    Parm m_Dim2_FEM;
    Parm m_Dim3_FEM;
    Parm m_Dim4_FEM;
    Parm m_Dim5_FEM;
    Parm m_Dim6_FEM;

    // Bush (PBUSH) values, in the structure's FEM units: K1-K3 force/length, K4-K6 moment/radian.
    Parm m_BushK[6];
    Parm m_BushB[6];
    Parm m_BushGE[6];

    bool m_Used;
protected:

};

class FeaLayer : public ParmContainer
{
public:
    FeaLayer( );
    virtual ~FeaLayer();

    virtual void Update( int cur_len_unit );

    virtual void GetTransMat( mat3 & T );
    virtual void GetInvTransMat( mat3 & Tinv );
    virtual void GetTrans2Mat( mat3 & T );

    virtual void build_L_stress( mat6 & L ) const;
    virtual void build_T_strain( mat6 & T ) const;

    virtual xmlNodePtr EncodeXml( xmlNodePtr & node );
    virtual xmlNodePtr DecodeXml( xmlNodePtr & node );

    string m_FeaMaterialID;

    Parm m_Thickness;
    Parm m_Theta;

    Parm m_Thickness_FEM;
};

class FeaMaterial : public ParmContainer
{
public:
    FeaMaterial( );
    virtual ~FeaMaterial();

    virtual void Update();

    virtual void ParmChanged( Parm* parm_ptr, int type );

    virtual xmlNodePtr EncodeXml( xmlNodePtr & node );
    virtual xmlNodePtr DecodeXml( xmlNodePtr & node );

    virtual void MakeMaterial( const string &id );

    double GetShearModulus();
    double GetShearModulus_FEM();

    void AddLayer( FeaLayer *lay )
    {
        lay->SetParentContainer( GetID() );
        m_LayerVec.push_back( lay );
        ReSuffixLayers();
    }

    // Number each layer's group by its place, as they are added, removed and moved.
    void ReSuffixLayers();
    FeaLayer* AddLayer();
    FeaLayer* GetCurrLayer();
    bool DeleteLayer( const string &id );
    bool ValidLayerInd( int index );
    void ReorderCurrentLayer( int action );
    FeaLayer* GetFeaLayer( const string &id );
    int GetCurrLayerIndex();
    void SetCurrLayerIndex( int index );

    vector < FeaLayer* > GetLayerVec()
    {
        return m_LayerVec;
    }
    int NumLayers()
    {
        return m_LayerVec.size();
    }

    void LaminateTheory();
    void GetCompliance( mat3 & S );
    void GetCTEVec( vec3 & alpha );

    void GetCprime( mat6 & C ) const;
    void GetAprime( vec6 &aprime ) const;

    void LaminateTheory3D();

    // Shell stiffness in FEM units from the layers, first layer on the -z side.  False if this is not a laminate, or
    // a layer has no material or no stiffness.
    bool GetLaminateShell( LaminateShell &shell ) const;

    Parm m_MassDensity;
    Parm m_ElasticModulus;
    Parm m_PoissonRatio;
    Parm m_ThermalExpanCoeff;
    Parm m_Thickness;

    // Units used to specify materials.
    IntParm m_LengthUnit;
    IntParm m_DensityUnit;
    IntParm m_ModulusUnit;
    IntParm m_TemperatureUnit;

    string m_Description;

    bool m_UserFeaMaterial;

    IntParm m_FeaMaterialType;

    // Orthotropic material properties
    Parm m_E1;
    Parm m_E2;
    Parm m_E3;
    Parm m_nu12;
    Parm m_nu13;
    Parm m_nu23;
    Parm m_G12;
    Parm m_G13;
    Parm m_G23;
    Parm m_A1;
    Parm m_A2;
    Parm m_A3;

    // In FEM output units.
    Parm m_MassDensity_FEM;
    Parm m_ElasticModulus_FEM;
    Parm m_ThermalExpanCoeff_FEM;
    Parm m_Thickness_FEM;

    Parm m_E1_FEM;
    Parm m_E2_FEM;
    Parm m_E3_FEM;
    Parm m_G12_FEM;
    Parm m_G13_FEM;
    Parm m_G23_FEM;
    Parm m_A1_FEM;
    Parm m_A2_FEM;
    Parm m_A3_FEM;

    vector < FeaLayer* > m_LayerVec;
    int m_CurrentLayerIndex;
    int m_FeaLayerCount;
};

// A fixed point picked for a connection: which structure, and which of the fixed point's copies.
struct FeaConnPoint
{
    string m_FixPtID;
    string m_StructID;
    int m_SurfIndex = 0;
};

class FeaConnection : public ParmContainer
{
public:

    FeaConnection();
    virtual ~FeaConnection()    {};

    virtual void Update();

    virtual BitMask GetAsBitMask();

    // Every parm's value, to tell when the connection's drawing is out of date.  Int and bool parms don't
    // move the change count.
    string ParmValueKey() const;

    virtual xmlNodePtr EncodeXml( xmlNodePtr & node );
    virtual xmlNodePtr DecodeXml( xmlNodePtr & node );

    virtual string MakeLabel();
    virtual string MakeName();

    virtual void LoadDrawObjs( std::vector< DrawObj* > & draw_obj_vec );
    virtual void UpdateDrawObjs();
    virtual void SetDrawObjHighlight ( bool highlight );

    string m_StartStructID;
    string m_StartFixPtID;
    IntParm m_StartFixPtSurfIndex;

    string m_EndStructID;
    string m_EndFixPtID;
    IntParm m_EndFixPtSurfIndex;

    IntParm m_ConMode;
    IntParm m_Constraints;

    // Connection Definition.  New files and old ones load as RBE2, the original connection.
    IntParm m_ConnType;
    IntParm m_SpiderMode;
    IntParm m_SpiderRings;
    Parm m_SpiderRadius;
    IntParm m_ManualElem;
    IntParm m_BushOrientMode;
    Parm m_BushOrientX;
    Parm m_BushOrientY;
    Parm m_BushOrientZ;

    string m_BushPropertyID;

    // Manual type: Connected Points after the end point.  The end point is always the first.
    vector < FeaConnPoint > m_ManualPts;

    bool UsesBush() const;
    bool UsesSpider() const;

    // Every Connected Point: the end point, then the manual points when the type is manual.
    vector < FeaConnPoint > GetConnectedPts() const;

    // Make sure a bush property is picked when the type needs one.
    void ValidateBushProperty();

    bool AddManualPt( const string &fixptid, const string &structid, int surfindex );
    bool DelManualPt( int index );

protected:

    DrawObj m_ConnLineDO;
    DrawObj m_ConnPtsDO;

};

class FeaAssembly;

// A load attachment rule: each of its load points is tied by one RBE3 to the nodes, on elements of its
// properties, within a region around the point.  So a set of load points (one per AVL strip, say) reaches
// the structure without a connection each.
class FeaLoadAttach : public ParmContainer
{
public:

    FeaLoadAttach();
    virtual ~FeaLoadAttach()    {};

    virtual xmlNodePtr EncodeXml( xmlNodePtr & node );
    virtual xmlNodePtr DecodeXml( xmlNodePtr & node );

    bool AddPoint( const string &fixptid, const string &structid, int surfindex );
    bool DelPoint( int index );

    // Every parm's value, to tell when the rule's drawing is out of date.
    string ParmValueKey() const;

    // The load points: the listed ones, then every copy of each fixed point in the assembly whose name
    // matches the filter, in order and once each.
    vector < FeaConnPoint > GetLoadPts( FeaAssembly* assy ) const;

    // Whether name matches a filter of * (any run) and ? (any one character), with the case ignored.
    static bool NameMatches( const string &name, const string &filter );

    IntParm m_Region;
    Parm m_Tol;
    Parm m_VecX;
    Parm m_VecY;
    Parm m_VecZ;
    IntParm m_MaxNodes;
    IntParm m_RefC;
    BoolParm m_SkipFixPtNodes;

    // Generated load points: one per U division of a Geom (as VSP2AVL's strips), mid strip at a chord fraction.
    BoolParm m_GenFlag;
    BoolParm m_GenSplitControl;
    Parm m_GenChordFrac;

    // A slab half thickness from each generated point's strip width instead of Tol.
    BoolParm m_AutoTol;
    Parm m_AutoTolFactor;
    Parm m_MinTol;

    vector < FeaConnPoint > m_Points;
    string m_NameFilter;
    vector < string > m_PropertyIDVec;
    string m_GenGeomID;
    string m_GenPrefix;       // Name prefix of the generated points; empty for <Geom name>_0.
};

class FeaAssembly : public ParmContainer
{
public:

    FeaAssembly();
    ~FeaAssembly();

    virtual void Update();

    virtual xmlNodePtr EncodeXml( xmlNodePtr & node );
    virtual xmlNodePtr DecodeXml( xmlNodePtr & node );

    virtual void AddStructure( const string &id );
    virtual void DelStructure( const string &id );

    virtual void GetAllFixPts( vector< FeaPart* > & fixpts, vector <string> &structids );
    virtual void AddConnection( const string &startid, const string &startstructid, int startindx,
                                const string &endid, const string &endstructid, int endindx );
    virtual void DelConnection( int index );

    // Number each connection's group by its place, as they are added and removed.
    void ReSuffixConnections();

    virtual FeaLoadAttach* AddLoadAttach();
    virtual bool DelLoadAttach( const string &id );
    void ReSuffixLoadAttach();

    virtual void ResetExportFileNames();


    AssemblySettings m_AssemblySettings;

    vector < string > m_StructIDVec;

    vector < FeaConnection* > m_ConnectionVec;

    vector < FeaLoadAttach* > m_LoadAttachVec;

};

class FeaBC : public ParmContainer
{
public:
    FeaBC( const string &m_StructID );
    ~FeaBC()       {};

    virtual void ParmChanged( Parm* parm_ptr, int type );

    virtual xmlNodePtr EncodeXml( xmlNodePtr & node );
    virtual xmlNodePtr DecodeXml( xmlNodePtr & node );

    virtual string GetDescription();
    virtual string GetDescriptionDOF();

    virtual BitMask GetAsBitMask();

    virtual void SetPartID( const string &id ) { m_PartID = id; }
    virtual string GetPartID()  { return m_PartID; }

    virtual void SetSubSurfID( const string &id ) { m_SubSurfID = id; }
    virtual string GetSubSurfID()  { return m_SubSurfID; }

    virtual void Update();

    IntParm m_FeaBCType;

    IntParm m_ConMode;
    IntParm m_Constraints;

    BoolParm m_XLTFlag;
    BoolParm m_XGTFlag;

    BoolParm m_YLTFlag;
    BoolParm m_YGTFlag;

    BoolParm m_ZLTFlag;
    BoolParm m_ZGTFlag;

    Parm m_XLTVal;
    Parm m_XGTVal;

    Parm m_YLTVal;
    Parm m_YGTVal;

    Parm m_ZLTVal;
    Parm m_ZGTVal;

protected:

    string m_StructID;
    string m_PartID;
    string m_SubSurfID;

};

#endif // !defined(FEASTRUCTURE_INCLUDED_)
