//--------------------------------------------------------------------------------------------------
/**
@file	rpcBox.cpp

@author	Randy Gaul
@date	10/10/2014

	Copyright (c) 2014 Randy Gaul http://www.randygaul.net

	This software is provided 'as-is', without any express or implied
	warranty. In no event will the authors be held liable for any damages
	arising from the use of this software.

	Permission is granted to anyone to use this software for any purpose,
	including commercial applications, and to alter it and redistribute it
	freely, subject to the following restrictions:
	  1. The origin of this software must not be misrepresented; you must not
	     claim that you wrote the original software. If you use this software
	     in a product, an acknowledgment in the product documentation would be
	     appreciated but is not required.
	  2. Altered source versions must be plainly marked as such, and must not
	     be misrepresented as being the original software.
	  3. This notice may not be removed or altered from any source distribution.
*/
//--------------------------------------------------------------------------------------------------

#include "rpcBox.h"
#include "../math/rpcVec3.h"

//--------------------------------------------------------------------------------------------------
// rpcBox
//--------------------------------------------------------------------------------------------------
rpcTransform rpcBox::WorldTransform( const rpcTransform& tx ) const
{
	if ( !HasLocalRotation( ) )
	{
		rpcTransform world;
		world.rotation = tx.rotation;
		world.position = tx.position + rpcMul( tx.rotation, local.position );
		return world;
	}

	return rpcMul( tx, local );
}

//--------------------------------------------------------------------------------------------------
bool rpcBox::TestPoint( const rpcTransform& tx, const rpcVec3& p ) const
{
	if ( meshMaterial >= 0 )
		return false;

	rpcTransform world = WorldTransform( tx );
	rpcVec3 p0 = rpcMulT( world, p );

	for ( int i = 0; i < 3; ++i )
	{
		r32 d = p0[ i ];
		r32 ei = e[ i ];

		if ( d > ei || d < -ei )
		{
			return false;
		}
	}

	return true;
}

//--------------------------------------------------------------------------------------------------
bool rpcBox::Raycast( const rpcTransform& tx, rpcRaycastData* raycast ) const
{
	// A mesh proxy has no geometry of its own: its `e` is the whole map, so a
	// box ray test against it would report a hit on the map's ceiling. The mesh
	// answers those rays itself (rpcScene::RaycastMeshes).
	if ( meshMaterial >= 0 )
		return false;

	rpcTransform world = WorldTransform( tx );
	rpcVec3 d = rpcMulT( world.rotation, raycast->dir );
	rpcVec3 p = rpcMulT( world, raycast->start );
	const r32 epsilon = r32( 1.0e-8 );
	r32 tmin = 0;
	r32 tmax = raycast->t;

	// t = (e[ i ] - p.[ i ]) / d[ i ]
	r32 t0;
	r32 t1;
	rpcVec3 n0;

	for ( int i = 0; i < 3; ++i )
	{
		// Check for ray parallel to and outside of AABB
		if ( rpcAbs( d[ i ] ) < epsilon )
		{
			// Detect separating axes
			if ( p[ i ] < -e[ i ] || p[ i ] > e[ i ] )
			{
				return false;
			}
		}

		else
		{
			r32 d0 = r32( 1.0 ) / d[ i ];
			r32 s = rpcSign( d[ i ] );
			r32 ei = e[ i ] * s;
			rpcVec3 n( 0, 0, 0 );
			n[ i ] = -s;

			t0 = -(ei + p[ i ]) * d0;
			t1 = (ei - p[ i ]) * d0;

			if ( t0 > tmin )
			{
				n0 = n;
				tmin = t0;
			}

			tmax = rpcMin( tmax, t1 );

			if ( tmin > tmax )
			{
				return false;
			}
		}
	}

	raycast->normal = rpcMul( world.rotation, n0 ); 
	raycast->toi = tmin;

	return true;
}

//--------------------------------------------------------------------------------------------------
bool rpcBox::SphereContact( const rpcTransform& tx, const rpcVec3& center, r32 radius,
                            rpcVec3* normal, rpcVec3* point, r32* separation ) const
{
	if ( meshMaterial >= 0 )
		return false;

	const rpcTransform world = WorldTransform( tx );
	const rpcVec3 c = rpcMulT( world, center );

	rpcVec3 closest;
	for ( int i = 0; i < 3; ++i )
		closest[ i ] = rpcClamp( -e[ i ], e[ i ], c[ i ] );

	const rpcVec3 delta = c - closest;
	const r32 dist2 = rpcDot( delta, delta );

	if ( dist2 > radius * radius )
		return false;

	if ( dist2 > r32( 1.0e-12 ) )
	{
		const r32 dist = rpcDistance( closest, c );
		*normal = rpcMul( world.rotation, delta / dist );
		*point = rpcMul( world, closest );
		*separation = dist - radius;
		return true;
	}

	// Center inside the box: the shallowest face is the way out.
	int axis = 0;
	r32 shallow = e.x - rpcAbs( c.x );
	for ( int i = 1; i < 3; ++i )
	{
		const r32 over = e[ i ] - rpcAbs( c[ i ] );
		if ( over < shallow )
		{
			shallow = over;
			axis = i;
		}
	}

	rpcVec3 n( r32( 0.0 ), r32( 0.0 ), r32( 0.0 ) );
	n[ axis ] = c[ axis ] >= r32( 0.0 ) ? r32( 1.0 ) : r32( -1.0 );

	rpcVec3 face = c;
	face[ axis ] = n[ axis ] * e[ axis ];

	// The sphere's SURFACE is `radius` past the face, not zero: without the
	// radius term a sphere that keeps sinking reports a shallower contact the
	// deeper it goes (measured: a car under 30 kN of downforce read 0.05 m of
	// travel instead of 0.27 and sank to the road).
	*normal = rpcMul( world.rotation, n );
	*point = rpcMul( world, face );
	*separation = -( radius + shallow );

	return true;
}

//--------------------------------------------------------------------------------------------------
void rpcBox::ComputeAABB( const rpcTransform& tx, rpcAABB* aabb ) const
{
	rpcTransform world = WorldTransform( tx );

	// OBB AABB: center +/- |R| * e (absolute rotation columns times extents),
	// equivalent to the 8-corner min/max at a fraction of the cost.
	const rpcMat3& R = world.rotation;
	rpcVec3 extent(
		rpcAbs( R.ex.x ) * e.x + rpcAbs( R.ey.x ) * e.y + rpcAbs( R.ez.x ) * e.z,
		rpcAbs( R.ex.y ) * e.x + rpcAbs( R.ey.y ) * e.y + rpcAbs( R.ez.y ) * e.z,
		rpcAbs( R.ex.z ) * e.x + rpcAbs( R.ey.z ) * e.y + rpcAbs( R.ez.z ) * e.z
	);

	aabb->min = world.position - extent;
	aabb->max = world.position + extent;
}

//--------------------------------------------------------------------------------------------------
void rpcBox::ComputeMass( rpcMassData* md ) const
{
	// A proxy's extents are the map, not a solid: contributing them to a body's
	// mass data would give it a planetary inertia. Proxies only ever sit on
	// static bodies, but the guard keeps that from being load-bearing.
	if ( meshMaterial >= 0 )
	{
		rpcIdentity( md->inertia );
		md->center = local.position;
		md->mass = r32( 0.0 );
		return;
	}

	// Calculate inertia tensor
	r32 ex2 = r32( 4.0 ) * e.x * e.x;
	r32 ey2 = r32( 4.0 ) * e.y * e.y;
	r32 ez2 = r32( 4.0 ) * e.z * e.z;
	r32 mass = r32( 8.0 ) * e.x * e.y * e.z * density;
	r32 x = r32( 1.0 / 12.0 ) * mass * (ey2 + ez2);
	r32 y = r32( 1.0 / 12.0 ) * mass * (ex2 + ez2);
	r32 z = r32( 1.0 / 12.0 ) * mass * (ex2 + ey2);
	rpcMat3 I = rpcDiagonal( x, y, z );

	// Transform tensor to local space
	I = local.rotation * I * rpcTranspose( local.rotation );
	rpcMat3 identity;
	rpcIdentity( identity );
	I += (identity * rpcDot( local.position, local.position ) - rpcOuterProduct( local.position, local.position )) * mass;

	md->center = local.position;
	md->inertia = I;
	md->mass = mass;
}

//--------------------------------------------------------------------------------------------------
const i32 kBoxIndices[ 36 ] = {
	1 - 1, 7 - 1, 5 - 1,
	1 - 1, 3 - 1, 7 - 1,
	1 - 1, 4 - 1, 3 - 1,
	1 - 1, 2 - 1, 4 - 1,
	3 - 1, 8 - 1, 7 - 1,
	3 - 1, 4 - 1, 8 - 1,
	5 - 1, 7 - 1, 8 - 1,
	5 - 1, 8 - 1, 6 - 1,
	1 - 1, 5 - 1, 6 - 1,
	1 - 1, 6 - 1, 2 - 1,
	2 - 1, 6 - 1, 8 - 1,
	2 - 1, 8 - 1, 4 - 1
};

//--------------------------------------------------------------------------------------------------
void rpcBox::Render( const rpcTransform& tx, bool awake, rpcRender* render ) const
{
	rpcTransform world = rpcMul( tx, local );

	rpcVec3 vertices[ 8 ] = {
		rpcVec3( -e.x, -e.y, -e.z ),
		rpcVec3( -e.x, -e.y,  e.z ),
		rpcVec3( -e.x,  e.y, -e.z ),
		rpcVec3( -e.x,  e.y,  e.z ),
		rpcVec3(  e.x, -e.y, -e.z ),
		rpcVec3(  e.x, -e.y,  e.z ),
		rpcVec3(  e.x,  e.y, -e.z ),
		rpcVec3(  e.x,  e.y,  e.z )
	};

	for ( i32 i = 0; i < 36; i += 3 )
	{
		rpcVec3 a = rpcMul( world, vertices[ kBoxIndices[ i ] ] );
		rpcVec3 b = rpcMul( world, vertices[ kBoxIndices[ i + 1 ] ] );
		rpcVec3 c = rpcMul( world, vertices[ kBoxIndices[ i + 2 ] ] );

		rpcVec3 n = rpcNormalize( rpcCross( b - a, c - a ) );

		//render->SetPenColor( 0.2f, 0.4f, 0.7f, 0.5f );
		//render->SetPenPosition( a.x, a.y, a.z );
		//render->Line( b.x, b.y, b.z );
		//render->Line( c.x, c.y, c.z );
		//render->Line( a.x, a.y, a.z );

		render->SetTriNormal( n.x, n.y, n.z );
		render->Triangle( a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z );
	}
}
