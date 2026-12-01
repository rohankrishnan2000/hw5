/*
 * STUDENT CODE - OPTIONAL - EDIT, REPLACE, OR DELETE
 */

#include "seafloor_survey.h"

#include <algorithm>

SeafloorSurvey::SeafloorSurvey(int robotCount)
    : debrisByRobot(robotCount)
{
}

void SeafloorSurvey::recordDebris(Location location)
{
  debrisByRobot[location.robot].push_back(location.segment);
}

int SeafloorSurvey::getSignalStrength(Location location) const
{
  int signalStrength = 0;
  const int robotCount = static_cast<int>(debrisByRobot.size());

  for (int difference = -1; difference <= 1; ++difference)
  {
    int nearbyRobot = location.robot + difference;
    if (nearbyRobot < 0)
    {
      nearbyRobot = robotCount - 1;
    }
    if (nearbyRobot >= robotCount)
    {
      nearbyRobot = 0;
    }

    const std::vector<int> &debris = debrisByRobot[nearbyRobot];
    const int firstSegment = location.segment - SIGNAL_RANGE;
    const int lastSegment = location.segment + SIGNAL_RANGE;
    auto first = std::lower_bound(debris.begin(), debris.end(), firstSegment);
    auto last = std::upper_bound(debris.begin(), debris.end(), lastSegment);
    signalStrength += static_cast<int>(last - first);
  }

  return signalStrength;
}
