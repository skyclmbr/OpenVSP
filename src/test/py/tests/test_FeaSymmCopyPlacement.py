# The symmetric copies of a structure's parts sit where the mirror of the main parts is.
#
# FEA parts are built on the main surface after it is placed, and each symmetric copy is made
# by moving that placed part with Geom::m_FeaTransMatVec.  That move has to undo the main
# copy's whole placement, symmetry origin included.  It once undid only the part relative to
# the symmetry origin, which left the origin's transform applied a second time: a wing with
# Sym About its own object origin at X = 6.25 had its mirrored skin and spar 6.25 aft of
# where they belong, and the same with a parent's origin.  With the vehicle origin, or an
# attach frame that is the vehicle frame, the stray transform is the identity and hid it.
#
# Each side is meshed on its own, so nodes need not pair up; the bounding boxes of the two
# halves of a mirrored mesh must match.

import os

import openvsp as vsp
import pytest


def _stl_vertices( path ):
    pts = []
    for line in open( path ):
        words = line.split()
        if words and words[0] == "vertex":
            pts.append( tuple( float( w ) for w in words[1:4] ) )
    return pts


def _half_bbox( pts, side ):
    half = [ ( x, abs( y ), z ) for ( x, y, z ) in pts if side * y > 1e-6 ]
    assert half, "no mesh on one side of y = 0"
    return [ min( p[i] for p in half ) for i in range( 3 ) ] + [ max( p[i] for p in half ) for i in range( 3 ) ]


def _wing( parent = "" ):
    if parent:
        return vsp.AddGeom( "WING", parent )
    return vsp.AddGeom( "WING" )


def _top_wing_object_origin():
    wid = _wing()
    vsp.SetParmVal( wid, "X_Rel_Location", "XForm", 6.25 )
    vsp.SetParmVal( wid, "Z_Rel_Location", "XForm", 1.95 )
    vsp.SetParmVal( wid, "Scale", "XForm", 1.1164 )
    vsp.SetParmVal( wid, "Sym_Ancestor", "Sym", 1 )                # itself
    vsp.SetParmVal( wid, "Sym_Ancestor_Origin_Flag", "Sym", 0 )    # object origin
    return wid


def _child_wing_parent_object_origin():
    pod = vsp.AddGeom( "POD" )
    vsp.SetParmVal( pod, "X_Rel_Location", "XForm", 3.0 )
    vsp.SetParmVal( pod, "Z_Rel_Location", "XForm", 1.0 )
    wid = _wing( pod )
    vsp.SetParmVal( wid, "X_Rel_Location", "XForm", 1.0 )
    vsp.SetParmVal( wid, "Sym_Ancestor", "Sym", 2 )                # parent
    vsp.SetParmVal( wid, "Sym_Ancestor_Origin_Flag", "Sym", 0 )
    return wid


def _top_wing_vehicle_origin():
    wid = _wing()
    vsp.SetParmVal( wid, "X_Rel_Location", "XForm", 6.25 )
    vsp.SetParmVal( wid, "Sym_Ancestor", "Sym", 0 )                # vehicle
    return wid


@pytest.mark.parametrize( "build", [ _top_wing_object_origin, _child_wing_parent_object_origin,
                                     _top_wing_vehicle_origin ] )
def test_symmetric_copy_mirrors_main( build, tmp_path ):
    vsp.VSPRenew()
    wid = build()
    vsp.Update()

    sind = vsp.AddFeaStruct( wid )
    vsp.AddFeaPart( wid, sind, vsp.FEA_SPAR )
    vsp.SetFeaMeshVal( wid, sind, vsp.CFD_MAX_EDGE_LEN, 1.0 )
    vsp.SetFeaMeshVal( wid, sind, vsp.CFD_MIN_EDGE_LEN, 0.2 )

    stl = os.path.join( str( tmp_path ), "symm.stl" )
    vsp.SetFeaMeshFileName( wid, sind, vsp.FEA_STL_FILE_NAME, stl )
    vsp.ComputeFeaMesh( wid, sind, vsp.FEA_STL_FILE_NAME )

    pts = _stl_vertices( stl )
    right = _half_bbox( pts, 1.0 )
    left = _half_bbox( pts, -1.0 )
    # Tolerance is mesh sampling of a curved skin; the offset this guards against is metres.
    assert right == pytest.approx( left, abs = 0.02 )

    vsp.VSPRenew()
