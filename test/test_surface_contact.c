// SPDX-License-Identifier: MIT
#include "test_macros.h"
#include "body.h"
#include "contact.h"
#include "physics_world.h"
#include "simd.h"
#include "box3d/box3d.h"
#include "box3d/collision.h"

typedef struct SurfaceSettings
{
	b3BodyId body;
	b3SurfaceVelocity velocity;
} SurfaceSettings;

static b3SurfaceVelocity SurfaceVelocity( b3BodyId body, void* context )
{
	const SurfaceSettings* settings = context;
	return B3_ID_EQUALS( body, settings->body ) ? settings->velocity : (b3SurfaceVelocity){ 0 };
}

// Colored convex, wide mesh and scalar overflow share the same surface/impulse contract.
static int SurfaceAndImpulse( int geometry, b3Quat rotation, int substeps )
{
	const float dt = 1.0f / 60.0f;
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.enableSleep = false;
	worldDef.workerCount = 2;
	worldDef.gravity = b3RotateVector( rotation, (b3Vec3){ 0, -9.8f, 0 } );
	b3WorldId world = b3CreateWorld( &worldDef );
	b3BodyDef def = b3DefaultBodyDef();
	def.rotation = rotation;
	def.position = b3ToPos( b3RotateVector( rotation, (b3Vec3){ 0, -0.5f, 0 } ) );
	b3BodyId floor = b3CreateBody( world, &def );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.friction = 1.0f;
	b3BoxHull plate = b3MakeBoxHull( 20, 0.5f, 20 );
	b3MeshData* mesh = NULL;
	if ( geometry == 1 )
	{
		b3Vec3 vertices[] = { { -20, 0.5f, -20 }, { -20, 0.5f, 20 }, { 20, 0.5f, 20 }, { 20, 0.5f, -20 } };
		int indices[] = { 0, 1, 2, 0, 2, 3 };
		b3MeshDef meshDef = { 0 };
		meshDef.vertices = vertices;
		meshDef.vertexCount = 4;
		meshDef.indices = indices;
		meshDef.triangleCount = 2;
		mesh = b3CreateMesh( &meshDef, NULL, 0 );
		b3CreateMeshShape( floor, &shapeDef, mesh, (b3Vec3){ 1, 1, 1 } );
	}
	else
	{
		// Repeated plates consume the dynamic body's graph colors and force overflow.
		int count = geometry == 2 ? B3_GRAPH_COLOR_COUNT + 2 : 1;
		for ( int i = 0; i < count; ++i ) b3CreateHullShape( floor, &shapeDef, &plate.base );
	}
	def.type = b3_dynamicBody;
	def.position = b3ToPos( b3RotateVector( rotation, (b3Vec3){ 2, 0.5f, 0 } ) );
	def.motionLocks.angularX = def.motionLocks.angularY = def.motionLocks.angularZ = true;
	b3BodyId body = b3CreateBody( world, &def );
	b3BoxHull box = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	b3CreateHullShape( body, &shapeDef, &box.base );
	SurfaceSettings settings = { .body = floor, .velocity.linear = b3RotateVector( rotation, (b3Vec3){ 2, 0, 0 } ) };
	b3World_SetSurfaceVelocityCallback( world, SurfaceVelocity, &settings );
	for ( int i = 0; i < 120; ++i ) b3World_Step( world, dt, substeps );
	b3Vec3 v = b3InvRotateVector( rotation, b3Body_GetLinearVelocity( body ) );
	ENSURE_SMALL( v.x - 2, 0.03f );
	ENSURE_SMALL( b3Length( b3SubPos( b3Body_GetPosition( floor ),
		b3ToPos( b3RotateVector( rotation, (b3Vec3){ 0, -0.5f, 0 } ) ) ) ), 0.00001f );
	if ( geometry == 2 )
	{
		ENSURE( b3GetWorldFromId( world )->constraintGraph.colors[B3_OVERFLOW_INDEX].contacts.count > 0 );
	}
	// A rotating surface has a position-dependent point velocity, not one conveyor vector.
	settings.velocity.linear = b3Vec3_zero;
	settings.velocity.angular = b3RotateVector( rotation, (b3Vec3){ 0, 1, 0 } );
	b3Body_SetTransform( body, def.position, rotation );
	b3Body_SetLinearVelocity( body, b3Vec3_zero );
	b3Body_SetMotionLocks( body, (b3MotionLocks){ 0 } );
	for ( int i = 0; i < 30; ++i ) b3World_Step( world, dt, substeps );
	b3Vec3 r = b3SubPos( b3Body_GetPosition( body ), b3Body_GetPosition( floor ) );
	ENSURE( b3Dot( b3Body_GetLinearVelocity( body ), b3Cross( settings.velocity.angular, r ) ) > 0.5f );
	ENSURE( b3Dot( b3Body_GetAngularVelocity( body ), settings.velocity.angular ) > 0.5f );
	// Disable the provider and measure the complete friction impulse, not the last substep.
	b3World_SetSurfaceVelocityCallback( world, NULL, NULL );
	b3Body_SetMotionLocks( body, def.motionLocks );
	b3Body_SetTransform( body, def.position, rotation );
	for ( int i = 0; i < 30; ++i ) b3World_Step( world, dt, substeps );
	b3Vec3 initial = b3RotateVector( rotation, (b3Vec3){ 2, 0, 0 } );
	b3Body_SetLinearVelocity( body, initial );
	b3Vec3 impulse = b3Vec3_zero;
	for ( int i = 0; i < 60; ++i )
	{
		b3World_Step( world, dt, substeps );
		b3ContactData data[B3_GRAPH_COLOR_COUNT + 4];
		int count = b3Body_GetContactData( body, data, ARRAY_COUNT( data ) );
		for ( int j = 0; j < count; ++j )
		{
			float sign = B3_ID_EQUALS( b3Shape_GetBody( data[j].shapeIdB ), body ) ? 1.0f : -1.0f;
			for ( int m = 0; m < data[j].manifoldCount; ++m )
			{
				const b3Manifold* manifold = data[j].manifolds + m;
				b3Vec3 total = manifold->totalFrictionImpulse;
				for ( int p = 0; p < manifold->pointCount; ++p ) total = b3MulAdd( total, manifold->points[p].totalNormalImpulse, manifold->normal );
				impulse = b3MulAdd( impulse, sign, total );
			}
		}
	}
	b3Vec3 expected = b3MulSV( b3Body_GetMass( body ), b3Sub( b3Sub( b3Body_GetLinearVelocity( body ), initial ), worldDef.gravity ) );
	ENSURE_SMALL( b3Length( b3Sub( impulse, expected ) ), 0.02f );
	// A conveyor is a friction target, not a normal motor.
	settings.velocity.angular = b3Vec3_zero;
	settings.velocity.linear = b3RotateVector( rotation, (b3Vec3){ 0, 1, 0 } );
	b3World_SetSurfaceVelocityCallback( world, SurfaceVelocity, &settings );
	b3Body_SetTransform( body, def.position, rotation );
	b3Body_SetLinearVelocity( body, b3Vec3_zero );
	b3World_Step( world, dt, substeps );
	ENSURE_SMALL( b3Dot( b3Body_GetLinearVelocity( body ), settings.velocity.linear ), 0.03f );
	b3DestroyWorld( world );
	if ( mesh != NULL ) b3DestroyMesh( mesh );
	return 0;
}

int SurfaceContactTest( void )
{
	int nativeWidth = b3GetSIMDWidth();
	b3Quat rotations[] = { b3Quat_identity,
		b3MakeQuatFromAxisAngle( (b3Vec3){ 0, 0, 1 }, 0.5f * B3_PI ),
		b3MakeQuatFromAxisAngle( (b3Vec3){ 1, 0, 0 }, B3_PI ) };
	for ( int width = 4; width <= nativeWidth; width += 4 )
	{
		b3SetSIMDWidth( width );
		for ( int geometry = 0; geometry < 3; ++geometry )
		{
			for ( int r = 0; r < ARRAY_COUNT( rotations ); ++r )
			{
				for ( int substeps = 1; substeps <= 4; substeps *= 4 )
				{
					ENSURE( SurfaceAndImpulse( geometry, rotations[r], substeps ) == 0 );
				}
			}
		}
	}
	b3SetSIMDWidth( 0 );
	return 0;
}
