import { initializeApp } from "firebase/app";
import { getAnalytics, isSupported } from "firebase/analytics";
import { getDatabase } from "firebase/database";

const firebaseConfig = {
  apiKey: "AIzaSyCnnxlhwHGQg1z60eiF_3fejQIIN92k4II",
  authDomain: "thevoiceless.firebaseapp.com",
  databaseURL: "https://thevoiceless-default-rtdb.asia-southeast1.firebasedatabase.app",
  projectId: "thevoiceless",
  storageBucket: "thevoiceless.firebasestorage.app",
  messagingSenderId: "885799004529",
  appId: "1:885799004529:web:d12274036760a42fa06ed0",
  measurementId: "G-SR3R6SRR6V"
};

export const app = initializeApp(firebaseConfig);
export const db = getDatabase(app);

export let analytics = null;
isSupported().then((supported) => {
  if (supported) {
    analytics = getAnalytics(app);
  }
});
