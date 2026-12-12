#include "pathplanner/lib/util/FlippingUtil.h"

using namespace pathplanner;

FlippingUtil::FieldSymmetry& FlippingUtil::sharedSymmetry() {
	static FieldSymmetry symmetry = kRotational;
	return symmetry;
}
