# Android Studio roboRIO Deploy and Debug

This project includes three Android Studio / IntelliJ run configurations in `.run/`.

## Normal deploy

Use `Deploy roboRIO 9999`.

It is equivalent to:

```bash
.\gradlew.bat deploy -PteamNumber=9999 --offline "-Dorg.gradle.java.home=C:\Users\Public\wpilib\2026\jdk"
```

## Debug deploy

Use `Deploy roboRIO Debug 9999` first.

It deploys with `-PdebugMode`, so the robot program starts with the Java debugger waiting on port `8349`.

Wait for this line:

```text
DEBUGGING ACTIVE ON PORT 8349!
```

Then start `Attach roboRIO Debug 9999` with the Debug button.

## Why this is two steps

Starting deploy and attach at the same time can make Android Studio attach before the roboRIO opens port `8349`, which causes:

```text
java.net.ConnectException: Connection refused
```

The two-step flow avoids that race.
