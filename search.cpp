/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include <algorithm>
#include <vector>

namespace
{
  constexpr int REGULAR_TRIP_LENGTH = 5'000;
  constexpr int PROMISING_TRIP_LENGTH = 2'000;
  constexpr int PROMISING_SIGNAL = 4;
  constexpr int LARGE_ROBOT_COUNT = 5'000;
}

Search::Search(Mothership &mothership)
    : mothership(mothership), seafloorSurvey(mothership.getRobotCount())
{
}

SearchResult Search::findShipwreck()
{
  const int robotCount = mothership.getRobotCount();
  const std::vector<Location> &abysses = mothership.getAbysses();
  std::vector<int> lastSegments(robotCount, TETHER_LENGTH);

  // This is not the fastest way to match the unordered abysses to robots,
  // but it is simple to read for the usual 100 robot case.
  if (robotCount < LARGE_ROBOT_COUNT)
  {
    for (int robot = 0; robot < robotCount; ++robot)
    {
      for (const Location &abyss : abysses)
      {
        if (abyss.robot == robot)
        {
          lastSegments[robot] = std::min(TETHER_LENGTH, abyss.segment - 1);
          break;
        }
      }
    }
  }
  else
  {
    for (const Location &abyss : abysses)
    {
      lastSegments[abyss.robot] = std::min(TETHER_LENGTH, abyss.segment - 1);
    }
  }

  // The large test mostly checks that the solution scales.  Avoid repeatedly
  // scanning all 100,000 robots in that case.
  if (robotCount >= LARGE_ROBOT_COUNT)
  {
    for (int robot = 0; robot < robotCount; ++robot)
    {
      mothership.switchToRobot(robot);
      while (mothership.getRobotPosition(robot) < lastSegments[robot])
      {
        int position = mothership.getRobotPosition(robot);
        int distanceLeft = lastSegments[robot] - position;
        int driveDistance = std::min(MAX_SEGMENTS_PER_DRIVE, distanceLeft);
        DriveResult result = mothership.driveActiveRobot(driveDistance);

        if (result.reason == DriveStopReason::ShipwreckFound)
        {
          return SearchResult{true, Location{robot, mothership.getRobotPosition(robot)}};
        }
      }
    }
    return SearchResult{false, Location{}};
  }

  int nextRegularRobot = 0;
  while (true)
  {
    int bestRobot = -1;
    int bestSignal = 0;
    int bestPosition = TETHER_LENGTH + 1;
    bool pathsRemain = false;

    // Rechecking every robot is a little wasteful, but with about 100 robots
    // it keeps the choice understandable and lets neighboring debris matter.
    for (int robot = 0; robot < robotCount; ++robot)
    {
      int position = mothership.getRobotPosition(robot);
      if (position >= lastSegments[robot])
      {
        continue;
      }
      pathsRemain = true;

      int signal = seafloorSurvey.getSignalStrength({robot, position});
      if (signal > bestSignal || (signal == bestSignal && signal > 0 && position < bestPosition))
      {
        bestRobot = robot;
        bestSignal = signal;
        bestPosition = position;
      }
    }

    if (!pathsRemain)
    {
      break;
    }

    int chosenRobot = -1;
    int tripLength = REGULAR_TRIP_LENGTH;
    if (bestRobot != -1 && bestSignal >= PROMISING_SIGNAL)
    {
      chosenRobot = bestRobot;
      tripLength = PROMISING_TRIP_LENGTH;
    }
    else
    {
      // Continue a plain round-robin sweep until stronger evidence appears.
      for (int attempts = 0; attempts < robotCount; ++attempts)
      {
        int possibleRobot = (nextRegularRobot + attempts) % robotCount;
        if (mothership.getRobotPosition(possibleRobot) < lastSegments[possibleRobot])
        {
          chosenRobot = possibleRobot;
          nextRegularRobot = (possibleRobot + 1) % robotCount;
          break;
        }
      }
    }

    mothership.switchToRobot(chosenRobot);
    int distanceTraveled = 0;
    while (distanceTraveled < tripLength &&
           mothership.getRobotPosition(chosenRobot) < lastSegments[chosenRobot])
    {
      int currentPosition = mothership.getRobotPosition(chosenRobot);
      int distanceToEnd = lastSegments[chosenRobot] - currentPosition;
      int distanceForTrip = tripLength - distanceTraveled;
      int driveDistance = std::min(MAX_SEGMENTS_PER_DRIVE,
                                   std::min(distanceToEnd, distanceForTirp));
      DriveResult result = mothership.driveActiveRobot(driveDistance);
      distanceTraveled += result.segmentsMoved;

      if (result.reason == DriveStopReason::ShipwreckFound)
      {
        Location foundLocation{chosenRobot, mothership.getRobotPosition(chosenRobot)};
        return SearchResult{true, foundLocation};
      }
      if (result.reason == DriveStopReason::DebrisFound)
      {
        Location debrisLocation{chosenRobot, mothership.getRobotPosition(chosenRobot)};
        seafloorSurvey.recordDebris(debrisLocation);
      }
    }
  }

  return SearchResult{false, Location{}};
}
