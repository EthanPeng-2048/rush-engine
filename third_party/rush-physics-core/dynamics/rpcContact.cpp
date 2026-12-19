//--------------------------------------------------------------------------------------------------
/**
@file	rpcContact.cpp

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

#include "rpcContact.h"
#include "rpcBody.h"
#include "../collision/rpcTriMesh.h"

//--------------------------------------------------------------------------------------------------
// rpcContact
//--------------------------------------------------------------------------------------------------
void rpcManifold::SetPair( rpcBox *a, rpcBox *b )
{
	A = a;
	B = b;

	sensor = A->sensor || B->sensor;
}

// Fill the manifold from the triangle mesh the proxy stands for.
//
// Penetration follows the rpcBoxtoBox convention: it is a SEPARATION, negative
// when overlapping (rpcIsland::Initialize and rpcContactSolver::SolvePosition
// both read it that way). The reference normal is the surface normal of the
// deepest contact, flipped when the proxy is the B side so it keeps pointing
// from A to B.
void rpcContactConstraint::SolveMeshCollision( rpcBox* proxy, rpcBox* box, r32 sign )
{
	rpcTriMesh::Hit hits[ 8 ];
	rpcVec3 normal( r32( 0.0 ), r32( 1.0 ), r32( 0.0 ) );

	const i32 count = proxy->mesh->BoxContacts( box, proxy->meshMaterial, sign, &normal, hits, 8 );

	manifold.normal = normal;
	manifold.contactCount = count;

	for ( i32 i = 0; i < count; ++i )
	{
		rpcContact* c = manifold.contacts + i;
		c->position = hits[ i ].point;
		c->penetration = hits[ i ].separation;
		c->fp.key = hits[ i ].feature;
	}
}

// Generate contact information
void rpcContactConstraint::SolveCollision( void )
{
	manifold.contactCount = 0;

	// A static mesh's proxies are real boxes in the broadphase but carry no
	// geometry: the contact has to come from the triangles (rpcTriMesh).
	if ( A->mesh && !B->mesh )
		SolveMeshCollision( A, B, r32( 1.0 ) );

	else if ( B->mesh && !A->mesh )
		SolveMeshCollision( B, A, r32( -1.0 ) );

	else
		rpcBoxtoBox( &manifold, A, B );

	// Capture the narrowphase result in each body's frame. Everything downstream
	// (island setup) re-projects from here, so the solver stays correct on the
	// substeps where narrowphase does not run.
	if ( manifold.contactCount > 0 )
	{
		const rpcTransform txA = bodyA->GetTransform( );
		const rpcTransform txB = bodyB->GetTransform( );
		const rpcMat3 invA = rpcTranspose( txA.rotation );
		const rpcMat3 invB = rpcTranspose( txB.rotation );
		const rpcVec3 centerA = bodyA->GetWorldCenter( );
		const rpcVec3 centerB = bodyB->GetWorldCenter( );
		const rpcVec3 localNormal = rpcMul( invA, manifold.normal );

		for ( i32 i = 0; i < manifold.contactCount; ++i )
		{
			rpcContact* c = manifold.contacts + i;
			c->localAnchorA = rpcMul( invA, c->position - centerA );
			c->localAnchorB = rpcMul( invB, c->position - centerB );
			c->localNormalA = localNormal;
		}
	}

	if ( manifold.contactCount > 0 )
	{
		if ( m_flags & eColliding )
			m_flags |= eWasColliding;

		else
			m_flags |= eColliding;
	}

	else
	{
		if ( m_flags & eColliding )
		{
			m_flags &= ~eColliding;
			m_flags |= eWasColliding;
		}

		else
			m_flags &= ~eWasColliding;
	}
}
