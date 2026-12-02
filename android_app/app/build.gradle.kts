plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

android {
    namespace = "com.example.bu03uwbtester"
    compileSdk = 34

    defaultConfig {
        applicationId = "com.example.bu03uwbtester"
        minSdk = 31
        targetSdk = 34
        versionCode = 1
        versionName = "1.0"
    }

    buildTypes {
        release {
            isMinifyEnabled = false
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }
    kotlinOptions {
        jvmTarget = "17"
    }
}

dependencies {
    implementation("androidx.core.uwb:uwb:1.0.0-alpha08")
    implementation("org.jetbrains.kotlinx:kotlinx-coroutines-android:1.8.1")
}
